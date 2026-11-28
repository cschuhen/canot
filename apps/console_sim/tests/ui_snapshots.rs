use std::path::PathBuf;

use console_core::{BusMode, ConsoleBusNode, ConsoleConfig, PageConfig, WidgetKind};
use console_sim::{compare_displays_pct, run_headless_suite};
use console_ui::catalog::{group_entries, PickerGroup};
use console_ui::theme::{BG, BORDER, CARD_BG};
use console_ui::widgets::{
    draw_tile, fill_bg_excluding_rects, rounded_exclusion_rects, tile_rect, TileViewData,
};
use console_ui::{ConsoleScreen, ConsoleUi, SCREEN_H, SCREEN_W};
use embedded_graphics::pixelcolor::Rgb565;
use embedded_graphics::prelude::*;
use embedded_graphics::primitives::{PrimitiveStyleBuilder, Rectangle, RoundedRectangle};
use embedded_graphics_simulator::SimulatorDisplay;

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

fn count_magenta_pixels(disp: &SimulatorDisplay<Rgb565>) -> u64 {
    let mut bad = 0u64;
    for y in 0..SCREEN_H as i32 {
        for x in 0..SCREEN_W as i32 {
            if disp.get_pixel(Point::new(x, y)) == Rgb565::MAGENTA {
                bad += 1;
            }
        }
    }
    bad
}

#[test]
fn zero_overdraw_bg_and_numeric_band_pixel_exact() {
    // 1. Verify fill_bg_excluding_rects + RoundedRectangle is 100% pixel-identical to naive fill_solid + RoundedRectangle
    let area = Rectangle::new(Point::zero(), Size::new(SCREEN_W, SCREEN_H));
    for radius in [8u32, 10, 12] {
        for stroke_w in [1u32, 2, 3] {
            let cards = [
                Rectangle::new(Point::new(24, 24), Size::new(340, 140)),
                Rectangle::new(Point::new(384, 24), Size::new(390, 210)),
                Rectangle::new(Point::new(100, 260), Size::new(600, 190)),
            ];
            let mut d_naive = SimulatorDisplay::<Rgb565>::new(Size::new(SCREEN_W, SCREEN_H));
            let mut d_opt = SimulatorDisplay::<Rgb565>::new(Size::new(SCREEN_W, SCREEN_H));
            d_naive.clear(Rgb565::MAGENTA).unwrap();
            d_opt.clear(Rgb565::MAGENTA).unwrap();

            d_naive.fill_solid(&area, BG).unwrap();
            let mut excl = Vec::new();
            for c in cards {
                for r in rounded_exclusion_rects(c, radius).into_iter().flatten() {
                    excl.push(r);
                }
            }
            fill_bg_excluding_rects(&mut d_opt, area, &excl, BG);

            let style = PrimitiveStyleBuilder::new()
                .fill_color(CARD_BG)
                .stroke_color(BORDER)
                .stroke_width(stroke_w)
                .build();
            for c in cards {
                let rr = RoundedRectangle::with_equal_corners(c, Size::new(radius, radius))
                    .into_styled(style);
                rr.draw(&mut d_naive).unwrap();
                rr.draw(&mut d_opt).unwrap();
            }

            assert_eq!(
                count_magenta_pixels(&d_opt),
                0,
                "MAGENTA pixel left unpainted for radius={} stroke_w={}",
                radius,
                stroke_w
            );
            assert_eq!(
                compare_displays_pct(&d_opt, &d_naive),
                100.0,
                "BG exclusion mismatch for radius={} stroke_w={}",
                radius,
                stroke_w
            );
        }
    }

    // 2. Verify all 10 screens + sparse/partial variants leave zero MAGENTA pixels behind
    let mut cfg = ConsoleConfig::default_boat();
    let mut sparse_page = PageConfig::new("Sparse", 4, 3);
    let _ = sparse_page.add_tile(cfg.pages[0].tiles[0].clone());
    let _ = sparse_page.add_tile(cfg.pages[0].tiles[4].clone());
    let _ = cfg.pages.push(sparse_page);
    let node = ConsoleBusNode::new(0x0042_0001, BusMode::Active, 5000);

    let check_screen = |name: &str, cfg: &ConsoleConfig, setup: &dyn Fn(&mut ConsoleUi)| {
        let mut ui = ConsoleUi::new();
        setup(&mut ui);
        let mut disp = SimulatorDisplay::<Rgb565>::new(Size::new(SCREEN_W, SCREEN_H));
        disp.clear(Rgb565::MAGENTA).unwrap();
        ui.render_full(&mut disp, cfg, &node, 1000);
        assert_eq!(
            count_magenta_pixels(&disp),
            0,
            "MAGENTA pixels remained on screen {}",
            name
        );
    };

    check_screen("BootDisclaimer", &cfg, &|ui| {
        ui.screen = ConsoleScreen::BootDisclaimer;
    });
    check_screen("Dashboard (boat P1)", &cfg, &|ui| {
        ui.screen = ConsoleScreen::Dashboard;
    });
    let mut sparse_cfg = cfg.clone();
    sparse_cfg.system.active_page_idx = 2;
    check_screen("Dashboard (sparse page)", &sparse_cfg, &|ui| {
        ui.screen = ConsoleScreen::Dashboard;
    });
    check_screen("MainMenu", &cfg, &|ui| {
        ui.screen = ConsoleScreen::MainMenu;
    });
    check_screen("PageEditor", &cfg, &|ui| {
        ui.screen = ConsoleScreen::PageEditor;
        ui.editor_page_idx = 2;
    });
    check_screen("TileEditor (new)", &cfg, &|ui| {
        ui.screen = ConsoleScreen::TileEditor;
        ui.editing_tile_idx = None;
    });
    check_screen("TileEditor (edit existing)", &cfg, &|ui| {
        ui.screen = ConsoleScreen::TileEditor;
        ui.editing_tile_idx = Some(0);
    });
    check_screen("SignalPicker (page 1)", &cfg, &|ui| {
        ui.screen = ConsoleScreen::SignalPicker;
        ui.picker_group = PickerGroup::Engine;
        ui.picker_scroll = 0;
    });
    let engine_len = group_entries(PickerGroup::Engine).len();
    let partial_scroll = engine_len.saturating_sub(engine_len % 5).min(engine_len.saturating_sub(1));
    check_screen("SignalPicker (last partial page)", &cfg, &|ui| {
        ui.screen = ConsoleScreen::SignalPicker;
        ui.picker_group = PickerGroup::Engine;
        ui.picker_scroll = partial_scroll;
    });
    check_screen("UnitSettings", &cfg, &|ui| {
        ui.screen = ConsoleScreen::UnitSettings;
    });
    check_screen("BusSettings", &cfg, &|ui| {
        ui.screen = ConsoleScreen::BusSettings;
    });
    check_screen("BatteryResetConfirm", &cfg, &|ui| {
        ui.screen = ConsoleScreen::BatteryResetConfirm;
    });
    check_screen("UsbFlashConfirm", &cfg, &|ui| {
        ui.screen = ConsoleScreen::UsbFlashConfirm;
    });

    // 3. Verify NumericCard tight band repaint across dynamic value/unit/stale transitions
    let cases = [
        ("2x1 hero", tile_rect(4, 3, 0, 0, 2, 1), true),
        ("1x1 tile", tile_rect(4, 3, 0, 1, 1, 1), false),
    ];
    let transitions = [
        ("--", "", true),
        ("5400", "rpm", false),
        ("700", "rpm", false),
        ("12345678", "rpm", false),
        ("-99.9", "°C", false),
        ("ERR", "", true),
    ];
    for (case_name, rect, is_hero) in cases {
        let mut d_inc = SimulatorDisplay::<Rgb565>::new(Size::new(SCREEN_W, SCREEN_H));
        d_inc.clear(BG).unwrap();

        let mut prev_unit = "";
        let mut prev_stale = true;
        for (step_idx, &(num, unit, stale)) in transitions.iter().enumerate() {
            let view = TileViewData::from_strs(
                "Engine Speed",
                num,
                unit,
                stale,
                is_hero,
                WidgetKind::NumericCard,
            );
            let out_dirty = step_idx == 0 || unit != prev_unit || stale != prev_stale;
            draw_tile(&mut d_inc, rect, &view, out_dirty, true);
            prev_unit = unit;
            prev_stale = stale;

            let mut d_ref = SimulatorDisplay::<Rgb565>::new(Size::new(SCREEN_W, SCREEN_H));
            d_ref.clear(BG).unwrap();
            draw_tile(&mut d_ref, rect, &view, true, true);

            assert_eq!(
                compare_displays_pct(&d_inc, &d_ref),
                100.0,
                "NumericCard tight-band mismatch on {} at step {} ({} {})",
                case_name,
                step_idx,
                num,
                unit
            );
        }
    }
}
