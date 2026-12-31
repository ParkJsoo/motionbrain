import unittest
from itertools import product

from learning.m3_motion import Decisions, HOLD, classify


def track(along, arc=1., jitter=0.):
    return dict(along=along, arc=arc, cross=0., jitter=jitter)


def evidence(dy=-2.):
    points = [dict(x=200, y=300 + (dy if i >= 3 else 0), method='markers')
              for i in range(6)]
    pairs = [dict(i=i, j=j, base=dict(xy=[0, 0], n=20, p90=.1),
                  jaw=dict(xy=[0, dy], peak=.85))
             for i, j in product(range(3), range(3, 6))]
    return dict(points=points, pairs=pairs)


class MotionTests(unittest.TestCase):
    def decide(self, a, b, **kw):
        return classify('up', lk=a, corr=b, ends=[[400, 300], [300, 300]],
                        tip_x=200, **kw)

    def test_agreement_and_threshold(self):
        self.assertEqual(self.decide(track(1.5), track(2)), Decisions(*['move'] * 3))
        self.assertEqual(self.decide(track(.5), track(1)), Decisions('flag', 'move', 'move'))
        self.assertEqual(self.decide(track(.4), track(.49)), Decisions(*['flag'] * 3))
        self.assertEqual(self.decide(track(.4), track(.5), direct=evidence()),
                         Decisions('flag', 'hold', 'hold'))
        self.assertEqual(self.decide(track(2, arc=0), track(2)), HOLD)

    def test_missing_geometry_and_bad_tracking(self):
        for ends in (None, [[1, 2], [1, 2]], [[1, 2], [1920, 20]]):
            self.assertEqual(classify('down', lk=track(1), corr=track(1), ends=ends,
                                      tip_x=90), Decisions('flag', 'hold', 'hold'))
        for t in (None, {}, track(float('nan')), track(2, jitter=1.51), track(True),
                  track(10**400), track(-10**308)):
            self.assertEqual(self.decide(t, track(2)), HOLD)

    def test_rotation_and_direction(self):
        t = dict(track(1), cross=2)
        kw = dict(lk=t, corr=t, ends=[[400, 200], [300, 300]], tip_x=250)
        self.assertEqual(classify('down', **kw).radius, 'move')
        self.assertEqual(classify('up', **kw).radius, 'flag')
        self.assertEqual(classify('other', **kw), HOLD)

    def test_direct_requires_every_pair(self):
        def check(d):
            return self.decide(track(1.49), track(1.51), direct=d)
        self.assertEqual(check(evidence(-1.5)), Decisions('hold', 'hold', 'move'))
        self.assertEqual(check(evidence(2)), HOLD)
        for change in (
            lambda d: d['pairs'].pop(),
            lambda d: d['pairs'][0].update(i=False),
            lambda d: d['pairs'][-1].update(i=0),
            lambda d: d['pairs'][-1]['base'].update(n=19),
            lambda d: d['pairs'][-1]['base'].update(xy=[0, -1]),
            lambda d: d['pairs'][-1]['jaw'].update(peak=.84),
            lambda d: d['pairs'][-1]['jaw'].update(xy=[0, -1.4]),
            lambda d: d['points'][2].update(x=201),
            lambda d: d['points'][3].update(y=299),
            lambda d: d['points'][5].update(method='other'),
            lambda d: d['points'][5].update(x=float('inf')),
        ):
            d = evidence()
            change(d)
            self.assertEqual(check(d), HOLD)

    def test_large_only_after_missing_track(self):
        t = dict(track(10), pivot=2, shift=10)
        ok = dict(lk=t, corr=t)
        bad = dict(lk=t, corr=dict(t, pivot=2.01))
        self.assertEqual(self.decide(None, t, center=ok).tip, 'move')
        self.assertEqual(self.decide(None, t, center=bad, plate=ok), HOLD)
        self.assertEqual(self.decide(None, t, plate=ok).tip, 'move')
        self.assertEqual(self.decide(track(1), t, center=ok), HOLD)
