"""Offline bounds for the large-travel extension; never opens CAN."""
import contextlib
import io
import math
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'host'))
import position_response_test as response


class LargeTravelTests(unittest.TestCase):
    def test_sine_envelope_stays_inside_requested_range(self):
        for amplitude,frequency in ((.5,.2),(1,.2),(1.5,.15)):
            duration,fn,meta=response.profile('sine',amplitude,frequency)
            self.assertEqual(fn(0),0)
            self.assertEqual(fn(duration),0)
            self.assertLessEqual(2*math.pi*amplitude*frequency,1.5)
            self.assertTrue(all(abs(fn(i*duration/10000))<=amplitude+1e-10 for i in range(10001)))
            self.assertAlmostEqual((meta['analysis_end']-meta['analysis_start'])*frequency,6)

    def test_long_reversal_has_full_dwell_and_final_zero(self):
        for amplitude,dwell in ((.5,2),(1,3),(1.5,4)):
            duration,fn,meta=response.profile('step',amplitude,1,dwell)
            self.assertEqual(duration,8*dwell)
            self.assertEqual(fn(5*dwell+.01),amplitude)
            self.assertEqual(fn(6*dwell+.01),-amplitude)
            self.assertEqual(fn(duration-.001),0)
            self.assertEqual(meta['segment_seconds'],dwell)

    def test_invalid_large_travel_requests_never_open_hardware(self):
        cases=[['step','--amplitude','1.5'],
               ['step','--amplitude','1.5','--travel-guard','1.8','--vmax','1','--step-seconds','3'],
               ['sine','--amplitude','1.5','--travel-guard','1.8','--frequency','2']]
        for flags in cases:
            with self.subTest(flags=flags),patch.object(response,'Rig') as rig,patch.object(sys,'argv',['test',*flags,'--output','unused-measurement.json']),contextlib.redirect_stderr(io.StringIO()):
                with self.assertRaises(SystemExit) as caught:response.main()
                self.assertEqual(caught.exception.code,2)
                rig.assert_not_called()


if __name__=='__main__':unittest.main()
