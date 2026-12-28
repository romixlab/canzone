//! Report of the time-triggered bus test (FEATURES.md M9), included by the `ttcan_bus` test of each board.

use embassy_time::{Duration, block_for};
use hil_common::ttcan::{CycleStats, DueFrame, Histogram};

/// Prints what this board saw in each phase. Only at the end: printing takes longer than a cycle.
pub fn print_phases(phases: &[CycleStats; 2]) {
    for (stats, phase) in phases.iter().zip(1..) {
        defmt::info!("=== phase {=u8}", phase);
        print_histogram("reference to reference", &stats.periods);
        defmt::info!("missed reference messages: {}", stats.missed_references);
        print_due("frame of B135B", &stats.master);
        print_due("frame of B129A", &stats.node);
        defmt::info!("frames with other identifiers: {}", stats.foreign);
    }
}

fn print_due(name: &str, frame: &DueFrame) {
    print_histogram(name, &frame.offsets);
    defmt::info!(
        "{=str}: missed {}, extra {}",
        name,
        frame.missed,
        frame.extra
    );
}

fn print_histogram(name: &str, histogram: &Histogram) {
    if histogram.count == 0 {
        defmt::info!("{=str}: none", name);
        return;
    }
    defmt::info!(
        "{=str}: {} values, {} to {} us, {} outside the bins",
        name,
        histogram.count,
        histogram.min,
        histogram.max,
        histogram.outside
    );
    for (value, count) in histogram.values() {
        defmt::info!("  {=u32} us: {=u32}", value, count);
        // the log buffer holds 1 KB
        block_for(Duration::from_millis(2));
    }
}
