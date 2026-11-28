use std::path::PathBuf;

use console_sim::run_headless_suite;

#[test]
fn console_ui_headless_snapshots_and_dirty_equivalence() {
    let base = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("target/test_snapshots");
    let out = base.join("png");
    let state = base.join("state");

    let report = run_headless_suite(&out, &state);

    assert_eq!(report.numeric_buf_a_equiv_pct, 100.0, "Numeric Buf A equivalence mismatch");
    assert_eq!(report.numeric_buf_b_equiv_pct, 100.0, "Numeric Buf B equivalence mismatch");
    assert_eq!(report.dial_buf_a_equiv_pct, 100.0, "Dial/Gauge Buf A equivalence mismatch");
    assert_eq!(report.dial_buf_b_equiv_pct, 100.0, "Dial/Gauge Buf B equivalence mismatch");

    assert!(
        report.numeric_avg_kb < 200.0,
        "Expected numeric dirty sub-rect avg < 200 KB/frame, got {:.1} KB",
        report.numeric_avg_kb
    );
    assert!(report.persisted_widgets_ok, "Tile editor config did not persist cleanly");
    assert!(report.tx_charge_reset_sent, "Charge reset did not queue CAN TX frame");
    assert!(report.usb_flash_requested, "USB flash confirm did not emit RebootToUsbFlash");

    for name in [
        "01_boot.png",
        "02_boat_dash.png",
        "03_menu.png",
        "04_unit_settings.png",
        "05_page_editor.png",
        "06_tile_editor_dial.png",
        "07_boat_dials_dash.png",
        "08_bus_settings.png",
        "09_battery_dash.png",
        "10_charge_reset_confirm.png",
        "11_usb_flash_confirm.png",
    ] {
        assert!(out.join(name).exists(), "Missing PNG snapshot {}", name);
    }
}
