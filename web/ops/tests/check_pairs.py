"""장비나 원본 파일 없이 관측 대조의 실패 경로를 검증한다."""
import json
from pathlib import Path
import sys
from unittest import TestCase, main
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import read_pairs as reader


class PairChecks(TestCase):
    def setUp(self):
        self.side = dict(frameIndex=2, imageFile='frame-0002.bgra.lzbitmap',
                         metadataFile='frame-0002.json', sourceEarliest=0.8)
        self.pair = dict(side=self.side, near={}, executionAuthorized=False, trainingEligible=False)

    def test_changed_external_time_inside_near_interval(self):
        original = dict(self.side, sourceEarliest=0.801)
        with patch.object(Path, 'read_bytes', side_effect=[json.dumps(self.pair), json.dumps(original)]), \
                patch.object(reader, 'side_image') as decode:
            with self.assertRaises(ValueError):
                reader.load_pair(Path('observe'), 1, {})
            decode.assert_not_called()

    def test_binding_swapped_but_capture_digest_unchanged(self):
        binding = dict(imageSha256='second', metadataSha256='meta')
        files = [json.dumps(v) for v in (self.pair, self.side, binding)]
        with patch.object(Path, 'read_bytes', side_effect=files), patch.object(reader, 'side_image'), \
                patch.object(reader, 'verified', return_value=json.dumps(dict(sha256='first'))), \
                patch.object(reader, '_validate_frame') as validate:
            with self.assertRaises(ValueError):
                reader.load_pair(Path('observe'), 1, {})
            validate.assert_not_called()

    def test_distinct_frame_keys(self):
        key = reader.frame_key('side', 'session-a:2', 'image')
        self.assertNotEqual(key, reader.frame_key('side', 'session-b:2', 'image'))
        self.assertNotEqual(key, reader.frame_key('side', 'session-a:2', 'other'))
        self.assertNotEqual(key, reader.frame_key('near', 'session-a:2', 'image'))


if __name__ == '__main__':
    main()
