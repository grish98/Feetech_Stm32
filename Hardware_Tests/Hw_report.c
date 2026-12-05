#include "Hw_report.h"

void HwReport_Pass(sts_test_report_t *report) {
    report->total_test_run++;
    report->tests_passed++;
}

void HwReport_Fail(sts_test_report_t *report, uint8_t test_id, sts_result_t error_code) {
    report->total_test_run++;
    report->tests_failed++;
    report->last_failed_test_id = test_id;
    report->last_error_code     = error_code;
}

void HwReport_Skip(sts_test_report_t *report) {
    report->total_test_run++;
    report->tests_skipped++;
}

void HwReport_TeardownFail(sts_test_report_t *report, sts_result_t error_code) {
    if (report->tests_failed == 0U) {
        HwReport_Fail(report, HW_TEST_ID_TEARDOWN, error_code);
    } else {
        report->tests_failed++;
    }
}

hw_run_outcome_t HwReport_ClassifyRun(const sts_test_report_t *report) {
    if (report->tests_failed > 0U || report->total_test_run != HW_TESTS_PER_RUN) {
        return HW_RUN_FAILED;
    }
    if (report->tests_skipped > 0U) {
        return HW_RUN_PASS_SKIPPED;
    }
    return HW_RUN_PASS_CLEAN;
}

void HwReport_Accumulate(hw_stress_totals_t *totals, const sts_test_report_t *report) {
    totals->total_skips            += report->tests_skipped;
    totals->total_quiescence_waits += report->quiescence_waits;
    totals->tests_passed           += report->tests_passed;

    hw_run_outcome_t outcome = HwReport_ClassifyRun(report);
    if (outcome == HW_RUN_PASS_CLEAN) {
        totals->run_pass_clean++;
    } else if (outcome == HW_RUN_PASS_SKIPPED) {
        totals->run_pass_skip++;
    } else {
        totals->run_fail++;
        if (report->tests_failed == 0U) {
            totals->run_incomplete++;
        }
        uint8_t fid = report->last_failed_test_id;
        if (fid >= 1U && fid <= HW_REPORT_MAX_TEST_ID) {
            totals->fail_counts[fid]++;
        }
    }
}

uint32_t HwReport_PassRatePercent(uint32_t passed_runs, uint32_t runs) {
    if (runs == 0U) {
        return 0U;
    }
    return (passed_runs * 100U) / runs;
}
