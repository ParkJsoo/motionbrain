"""Offline check of robot gripper proposals using gradient orientations."""
import math

import cv2
import numpy as np

from learning import robot_yolo as data

WINDOW = (96, 64)
SEED = 42


def synthetic_watch(rng):
    """A curved dark band, buckle and holes over a wrist, with varying rotation."""
    skin = np.array([100, 118, 166]) * rng.uniform(.55, 1.35)
    image = np.full((128, 160, 3), rng.integers(135, 220), np.uint8)
    width = int(rng.integers(28, 62))
    shade = int(rng.integers(15, 68))
    y = int(rng.integers(53, 75))
    cv2.rectangle(image, (80-width, 0), (80+width, 127), tuple(skin), -1)
    cv2.ellipse(image, (80, y), (width+3, 17), 0, 0, 180, (shade,)*3, 16)
    cv2.rectangle(image, (64, y+8), (96, y+25), (shade+25,)*3, 2)
    for x in (72, 80, 88):
        cv2.circle(image, (x, y+15), 2, (5,)*3, -1)
    matrix = cv2.getRotationMatrix2D((80, 64), rng.uniform(-70, 70), rng.uniform(.65, 1.2))
    return cv2.warpAffine(image, matrix, (160, 128), borderMode=cv2.BORDER_REFLECT)[32:96, 32:128]


def crop(image, box, jitter=None):
    x, y, w, h = box.x, box.y, box.w, box.h
    if jitter is not None:
        x += w*jitter.uniform(-.12, .12)
        y += h*jitter.uniform(-.12, .12)
        w *= jitter.uniform(.9, 1.12)
        h *= jitter.uniform(.9, 1.12)
    return image[max(0, int(y)):math.ceil(y+h), max(0, int(x)):math.ceil(x+w)]


class GripperVerifier:
    """Fit on training images only. Do not assign scores to missing detections."""

    def __init__(self, root, expected_source, *, watches=True):
        backgrounds = {}
        identities = {}
        groups, source = data.dataset(root, backgrounds=backgrounds, identities=identities)
        if source != expected_source:
            raise ValueError('gripper training data must match the YOLO training dataset')
        if not backgrounds:
            raise ValueError('expected annotated training camera regions')
        if (not callable(getattr(cv2, 'HOGDescriptor', None))
                or not callable(getattr(getattr(cv2, 'ml', None), 'SVM_create', None))):
            raise RuntimeError('gripper verification requires OpenCV HOGDescriptor and ml.SVM_create; '
                               'use opencv-python-headless==4.12.0.88 in a separate environment')
        self.training_hashes = {value for kind, value in identities['train'] if kind == 'hash'}
        self.hog = cv2.HOGDescriptor(WINDOW, (16, 16), (8, 8), (8, 8), 9)
        rng = np.random.default_rng(SEED)
        synth = np.random.default_rng(SEED + 1)
        positive, negative = [], []
        for name, image, boxes in groups['train']:
            positive.append(self.features(crop(image, boxes[1])))
            positive.append(self.features(crop(image, boxes[1], rng)))
            if name in backgrounds:
                negative.append(self.features(crop(image, backgrounds[name])))
        self.info = dict(manifestSha256=source['manifestSha256'], seed=SEED,
                         positive=len(positive), camera=len(negative),
                         watches=len(groups['train']) if watches else 0)
        for _ in range(self.info['watches']):
            negative.append(self.features(synthetic_watch(synth)))
        labels = np.array([1]*len(positive) + [-1]*len(negative), np.int32)
        self.svm = cv2.ml.SVM_create()
        self.svm.setType(cv2.ml.SVM_C_SVC)
        self.svm.setKernel(cv2.ml.SVM_LINEAR)
        self.svm.setC(.1)
        if not self.svm.train(np.stack(positive + negative), cv2.ml.ROW_SAMPLE, labels):
            raise ValueError('gripper verification training failed')

    def features(self, patch):
        gray = cv2.cvtColor(cv2.resize(patch, WINDOW, interpolation=cv2.INTER_AREA),
                            cv2.COLOR_BGR2GRAY)
        return self.hog.compute(gray).ravel()

    def filter(self, image, detections):
        accepted = []
        for box in detections:
            if box.label != data.CLASSES[1]:
                accepted.append(box)
                continue
            descriptor = self.features(crop(image, box))
            _, labels = self.svm.predict(descriptor[None, :])
            if labels[0, 0] == 1:
                accepted.append(box)
        return accepted
