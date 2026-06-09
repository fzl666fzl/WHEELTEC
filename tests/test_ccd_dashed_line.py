from pathlib import Path
import unittest


ROOT_DIR = Path(__file__).resolve().parents[1]
if (ROOT_DIR / "HARDWARE/adc.c").exists() and (ROOT_DIR / "BALANCE/balance.c").exists():
    PROJECT_DIR = ROOT_DIR
else:
    STM32_SOURCE_DIR = next(ROOT_DIR.glob("6.STM32*"))
    MAIN_CODE_DIR = next(STM32_SOURCE_DIR.glob("V2.0*"))
    PROJECT_DIR = next(
        path for path in MAIN_CODE_DIR.glob("L150Pro_C30D(2.0)_*")
        if (path / "HARDWARE/adc.c").exists() and (path / "BALANCE/balance.c").exists()
    )

CCD_CENTER = 64
CCD_EDGE_BEGIN = 5
CCD_EDGE_END = 123
CCD_MIN_CONTRAST = 8
CCD_MIN_LINE_WIDTH = 4
CCD_MAX_LINE_WIDTH = 90
CCD_LOST_HOLD_FRAMES = 75
CCD_MAX_MEDIAN_STEP = 64
CCD_ZEBRA_MIN_CONTRAST = 35
CCD_ZEBRA_MIN_RUN_WIDTH = 3
CCD_ZEBRA_MAX_RUN_WIDTH = 14
CCD_ZEBRA_CONFIRM_FRAMES = 2
CCD_ZEBRA_WIDTH_MAX_CHANGE = 4
CCD_ZEBRA_SIDE_MARGIN = 2
CCD_ZEBRA_SIDE_WHITE_POINTS = 5


class CcdZebraStopDetector:
    def __init__(self):
        self.confirm_count = 0
        self.stop_flag = False
        self.last_main_width = 0
        self.last_main_valid = False

    def reset(self):
        self.confirm_count = 0
        self.stop_flag = False
        self.last_main_width = 0
        self.last_main_valid = False

    def update(self, frame):
        value_max = max(frame[CCD_EDGE_BEGIN:CCD_EDGE_END])
        value_min = min(frame[CCD_EDGE_BEGIN:CCD_EDGE_END])
        threshold = (value_max + value_min) // 2
        if value_max - value_min < CCD_ZEBRA_MIN_CONTRAST:
            self.confirm_count = 0
            self.last_main_valid = False
            return self.stop_flag

        main = self._find_main_run(frame, threshold)
        if main is None:
            self.confirm_count = 0
            self.last_main_valid = False
            return self.stop_flag

        left, right, width = main
        left_points = self._count_white_points(frame, CCD_EDGE_BEGIN, max(CCD_EDGE_BEGIN, left - CCD_ZEBRA_SIDE_MARGIN), threshold)
        right_points = self._count_white_points(frame, min(CCD_EDGE_END, right + CCD_ZEBRA_SIDE_MARGIN + 1), CCD_EDGE_END, threshold)
        width_stable = (
            not self.last_main_valid or
            abs(width - self.last_main_width) <= CCD_ZEBRA_WIDTH_MAX_CHANGE
        )

        self.last_main_width = width
        self.last_main_valid = True

        if width_stable and left_points >= CCD_ZEBRA_SIDE_WHITE_POINTS and right_points >= CCD_ZEBRA_SIDE_WHITE_POINTS:
            self.confirm_count += 1
            if self.confirm_count >= CCD_ZEBRA_CONFIRM_FRAMES:
                self.stop_flag = True
        else:
            self.confirm_count = 0
        return self.stop_flag

    @staticmethod
    def _find_main_run(frame, threshold):
        best = None
        best_delta = 128
        run = 0
        run_start = 0
        for index, value in enumerate(frame[CCD_EDGE_BEGIN:CCD_EDGE_END], start=CCD_EDGE_BEGIN):
            if value > threshold:
                if run == 0:
                    run_start = index
                run += 1
            else:
                if CCD_ZEBRA_MIN_RUN_WIDTH <= run <= CCD_ZEBRA_MAX_RUN_WIDTH:
                    center = (run_start + index - 1) // 2
                    delta = abs(center - CCD_CENTER)
                    if delta < best_delta:
                        best = (run_start, index - 1, run)
                        best_delta = delta
                run = 0
        if CCD_ZEBRA_MIN_RUN_WIDTH <= run <= CCD_ZEBRA_MAX_RUN_WIDTH:
            center = (run_start + CCD_EDGE_END - 1) // 2
            delta = abs(center - CCD_CENTER)
            if delta < best_delta:
                best = (run_start, CCD_EDGE_END - 1, run)
        return best

    @staticmethod
    def _count_white_points(frame, begin, end, threshold):
        return sum(1 for value in frame[begin:end] if value > threshold)


class CcdMedianTracker:
    def __init__(self):
        self.last_median = CCD_CENTER
        self.lost_count = CCD_LOST_HOLD_FRAMES
        self.last_line_type = 0

    def update(self, frame):
        threshold = (max(frame[CCD_EDGE_BEGIN:CCD_EDGE_END]) +
                     min(frame[CCD_EDGE_BEGIN:CCD_EDGE_END])) // 2
        if max(frame[CCD_EDGE_BEGIN:CCD_EDGE_END]) - min(frame[CCD_EDGE_BEGIN:CCD_EDGE_END]) < CCD_MIN_CONTRAST:
            return self._lost()

        dark = self._find_candidate(frame, threshold, bright_line=False)
        bright = self._find_candidate(frame, threshold, bright_line=True)
        candidate = self._choose_candidate(dark, bright)
        if candidate is None:
            return self._lost()

        median, line_type = candidate
        delta = median - self.last_median
        if delta > CCD_MAX_MEDIAN_STEP:
            median = self.last_median + CCD_MAX_MEDIAN_STEP
        elif delta < -CCD_MAX_MEDIAN_STEP:
            median = self.last_median - CCD_MAX_MEDIAN_STEP

        self.last_median = median
        self.last_line_type = line_type
        self.lost_count = 0
        return median

    def _lost(self):
        if self.lost_count < CCD_LOST_HOLD_FRAMES:
            self.lost_count += 1
            return self.last_median
        self.last_median = CCD_CENTER
        return CCD_CENTER

    def _choose_candidate(self, dark, bright):
        if dark and bright:
            dark_delta = abs(dark[0] - self.last_median)
            bright_delta = abs(bright[0] - self.last_median)
            if self.last_line_type == 1 and bright_delta <= dark_delta:
                return bright
            if dark_delta <= bright_delta:
                return dark
            return bright
        return dark or bright

    @staticmethod
    def _find_candidate(frame, threshold, bright_line):
        left = 0
        right = 0

        for i in range(5, 118):
            if bright_line:
                edge = (frame[i] < threshold and frame[i + 1] < threshold and frame[i + 2] < threshold and
                        frame[i + 3] > threshold and frame[i + 4] > threshold and frame[i + 5] > threshold)
            else:
                edge = (frame[i] > threshold and frame[i + 1] > threshold and frame[i + 2] > threshold and
                        frame[i + 3] < threshold and frame[i + 4] < threshold and frame[i + 5] < threshold)
            if edge:
                left = i + 2
                break

        for j in range(118, 5, -1):
            if bright_line:
                edge = (frame[j] > threshold and frame[j + 1] > threshold and frame[j + 2] > threshold and
                        frame[j + 3] < threshold and frame[j + 4] < threshold and frame[j + 5] < threshold)
            else:
                edge = (frame[j] < threshold and frame[j + 1] < threshold and frame[j + 2] < threshold and
                        frame[j + 3] > threshold and frame[j + 4] > threshold and frame[j + 5] > threshold)
            if edge:
                right = j + 2
                break

        width = right - left
        if left == 0 or right == 0 or width < CCD_MIN_LINE_WIDTH or width > CCD_MAX_LINE_WIDTH:
            return None
        return ((left + right) // 2, 1 if bright_line else 0)


def dark_line(left, right):
    frame = [220] * 128
    for i in range(left, right + 1):
        frame[i] = 30
    return frame


def bright_line(left, right):
    frame = [30] * 128
    for i in range(left, right + 1):
        frame[i] = 220
    return frame


def zebra_crossing_frame():
    frame = [30] * 128
    for left in range(25, 95, 9):
        for i in range(left, left + 5):
            frame[i] = 220
    return frame


def partial_zebra_crossing_frame():
    frame = [30] * 128
    for left in (42, 51, 60, 69):
        for i in range(left, left + 5):
            frame[i] = 220
    return frame


def zebra_stop_line_frame():
    return bright_line(18, 110)


def unstable_zebra_width_frame():
    frame = [30] * 128
    for left, right in ((35, 39), (52, 63), (84, 88), (96, 100)):
        for i in range(left, right + 1):
            frame[i] = 220
    return frame


def turn_curve_false_positive_frame():
    frame = [30] * 128
    for left in (15, 26, 37, 74):
        for i in range(left, left + 5):
            frame[i] = 220
    return frame


def parking_slot_frame():
    frame = [30] * 128
    for i in range(20, 110, 6):
        frame[i] = 80
    return frame


class CcdDashedLineTest(unittest.TestCase):
    def test_ccd_default_speed_is_one_third_of_factory(self):
        source = (PROJECT_DIR / "BALANCE/balance.c").read_text(encoding="gbk")
        self.assertIn("RC_Velocity_CCD=350.0f/3.0f", source)

    def test_ccd_turn_gains_match_one_third_speed(self):
        source = (PROJECT_DIR / "BALANCE/system.c").read_text(encoding="gbk")
        self.assertIn("float CCD_KP=60,CCD_KI=180", source)
        self.assertIn("float Tank_Car_CCD_KP=45,Tank_Car_CCD_KI=180", source)
        self.assertIn("float Omni_Car_CCD_KP=12,Omni_Car_CCD_KI=140", source)

    def test_adc_source_has_explicit_dashed_line_hold(self):
        source = (PROJECT_DIR / "HARDWARE/adc.c").read_text(encoding="gbk")
        self.assertIn("CCD_LOST_HOLD_FRAMES  75", source)
        self.assertIn("CCD_MAX_MEDIAN_STEP             64", source)
        self.assertIn("Lost_Line_Count", source)

    def test_source_wires_zebra_stop_flag_to_ccd_control(self):
        adc_source = (PROJECT_DIR / "HARDWARE/adc.c").read_text(encoding="gbk")
        adc_header = (PROJECT_DIR / "HARDWARE/adc.h").read_text(encoding="gbk")
        balance_source = (PROJECT_DIR / "BALANCE/balance.c").read_text(encoding="gbk")
        self.assertIn("CCD_ZEBRA_WIDTH_MAX_CHANGE", adc_source)
        self.assertIn("CCD_ZEBRA_SIDE_WHITE_POINTS", adc_source)
        self.assertIn("CCD_Zebra_Stop_Flag", adc_source)
        self.assertIn("CCD_Zebra_Confirm_Count=0", adc_source)
        self.assertIn("Mode  != CCD_Line_Patrol_Mode", adc_source)
        self.assertIn("extern u8 CCD_Zebra_Stop_Flag", adc_header)
        self.assertIn("if(CCD_Zebra_Stop_Flag)", balance_source)

    def test_zebra_crossing_sets_stop_after_confirmation(self):
        detector = CcdZebraStopDetector()
        self.assertFalse(detector.update(zebra_crossing_frame()))
        self.assertTrue(detector.update(zebra_crossing_frame()))

    def test_partial_zebra_crossing_sets_stop_after_confirmation(self):
        detector = CcdZebraStopDetector()
        self.assertFalse(detector.update(partial_zebra_crossing_frame()))
        self.assertTrue(detector.update(partial_zebra_crossing_frame()))

    def test_single_wide_line_does_not_set_zebra_stop(self):
        detector = CcdZebraStopDetector()
        for _ in range(CCD_ZEBRA_CONFIRM_FRAMES + 2):
            self.assertFalse(detector.update(zebra_stop_line_frame()))

    def test_unstable_zebra_width_does_not_confirm_stop(self):
        detector = CcdZebraStopDetector()
        self.assertFalse(detector.update(zebra_crossing_frame()))
        self.assertFalse(detector.update(unstable_zebra_width_frame()))

    def test_turn_curve_segments_do_not_set_zebra_stop(self):
        detector = CcdZebraStopDetector()
        for _ in range(CCD_ZEBRA_CONFIRM_FRAMES + 2):
            self.assertFalse(detector.update(turn_curve_false_positive_frame()))

    def test_zebra_stop_resets_when_leaving_ccd_mode(self):
        detector = CcdZebraStopDetector()
        self.assertFalse(detector.update(zebra_crossing_frame()))
        self.assertTrue(detector.update(zebra_crossing_frame()))
        detector.reset()
        self.assertFalse(detector.stop_flag)
        self.assertFalse(detector.update(zebra_crossing_frame()))

    def test_parking_slot_lines_do_not_set_stop(self):
        detector = CcdZebraStopDetector()
        for _ in range(CCD_ZEBRA_CONFIRM_FRAMES + 2):
            self.assertFalse(detector.update(parking_slot_frame()))

    def test_single_bright_line_does_not_set_zebra_stop(self):
        detector = CcdZebraStopDetector()
        for _ in range(CCD_ZEBRA_CONFIRM_FRAMES + 2):
            self.assertFalse(detector.update(bright_line(52, 76)))

    def test_tracks_factory_dark_line(self):
        tracker = CcdMedianTracker()
        self.assertEqual(63, tracker.update(dark_line(52, 76)))

    def test_tracks_bright_line_on_dark_field(self):
        tracker = CcdMedianTracker()
        self.assertEqual(63, tracker.update(bright_line(52, 76)))

    def test_holds_last_median_across_short_dash_gap(self):
        tracker = CcdMedianTracker()
        self.assertEqual(73, tracker.update(bright_line(62, 86)))
        for _ in range(CCD_LOST_HOLD_FRAMES):
            self.assertEqual(73, tracker.update([30] * 128))

    def test_recenters_after_long_lost_line(self):
        tracker = CcdMedianTracker()
        self.assertEqual(73, tracker.update(bright_line(62, 86)))
        for _ in range(CCD_LOST_HOLD_FRAMES):
            self.assertEqual(73, tracker.update([30] * 128))
        self.assertEqual(CCD_CENTER, tracker.update([30] * 128))


if __name__ == "__main__":
    unittest.main()
