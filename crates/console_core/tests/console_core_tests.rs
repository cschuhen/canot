use console_core::{
    derived_metadata, eval_derived, AppProfile, BusMode, CanSimEngine, ConfigStore, ConsoleBusNode,
    ConsoleConfig, DataSource, DerivedId, LayoutError, PageConfig, SignalKey, SimMode, StdFsStore,
    TileConfig,
};
use iso11783_data::decode::{format_reading, SignalId, SignalValue};
use j1939_async::can::{new_id, Id};
use j1939_async::pgn;
use j1939_async::process_data::{Command, ProcessData, DDI_PROP_TOTAL_CHARGE};
use std::time::{SystemTime, UNIX_EPOCH};

fn approx(a: f64, b: f64, eps: f64) {
    let d = (a - b).abs();
    assert!(d <= eps, "expected {a} ≈ {b} (diff {d} > {eps})");
}

#[test]
fn round_trip_boat_sim_through_bus_node_derived_and_units() {
    let mut sim = CanSimEngine::new(SimMode::Boat);
    let mut node = ConsoleBusNode::new(42, BusMode::Active, 5000);
    node.ensure_registered();

    // Advance 3 seconds in 100 ms ticks so claim completes (250 ms) and slow Fast-Packet PGNs emit
    for step_idx in 0..30u64 {
        let now_ms = (step_idx + 1) * 100;
        let frames = sim.step(100);
        for f in frames {
            node.on_frame(f.id(), f.data(), now_ms);
        }
        node.tick(100, now_ms);
    }

    assert!(node.claimed_address().is_some());
    assert!(node.rx_count > 10);

    let cfg = ConsoleConfig::default_boat();
    let now_ms = 3000;

    // RPM, Coolant Temp, Fuel Flow, SOG, Depth should all be fresh
    let rpm = node
        .cache
        .get_fresh(&SignalKey::new(SignalId::EngineRpm, 0), now_ms, 5000)
        .unwrap();
    assert!(matches!(rpm.value, SignalValue::F64(hz) if hz > 5.0));

    let temp = node
        .cache
        .get_fresh(&SignalKey::new(SignalId::EngineTemp, 0), now_ms, 5000)
        .unwrap();
    assert!(matches!(temp.value, SignalValue::F64(k) if k > 300.0));

    // Fuel Economy derived field should evaluate cleanly and format in L/100km
    let econ_val = eval_derived(
        DerivedId::FuelEconomy { instance: 0 },
        &node.cache,
        &node.trips,
        now_ms,
        5000,
    );
    match econ_val {
        SignalValue::F64(m3_per_m) => {
            let meta = derived_metadata(DerivedId::FuelEconomy { instance: 0 });
            let fmt = cfg.unit_profile.format_si(meta.category, m3_per_m).unwrap();
            assert_eq!(fmt.unit_text.as_str(), "L/100km");
            assert!(fmt.value > 5.0 && fmt.value < 500.0);
        }
        other => panic!("expected F64 fuel economy, got {other:?}"),
    }

    // Trip accumulators should have accumulated fuel, distance, and engine time
    assert!(node.trips.fuel_used_m3 > 0.0);
    assert!(node.trips.distance_m > 0.0);
    assert!(node.trips.engine_run_s > 2.5);

    // Staleness check: jumping 10s ahead without frames expires fresh cache entries
    assert!(node
        .cache
        .get_fresh(&SignalKey::new(SignalId::EngineRpm, 0), now_ms + 10_000, 5000)
        .is_none());
    assert_eq!(
        eval_derived(
            DerivedId::FuelEconomy { instance: 0 },
            &node.cache,
            &node.trips,
            now_ms + 10_000,
            5000,
        ),
        SignalValue::NotAvailable
    );
}

#[test]
fn round_trip_battery_sim_and_charge_reset() {
    let mut sim = CanSimEngine::new(SimMode::BatteryMonitor);
    let mut node = ConsoleBusNode::new(99, BusMode::Active, 5000);
    node.ensure_registered();

    for i in 0..8u64 {
        let now_ms = (i + 1) * 100;
        for f in sim.step(100) {
            node.on_frame(f.id(), f.data(), now_ms);
        }
        node.tick(100, now_ms);
    }

    let solar_power = eval_derived(
        DerivedId::DcPower { element: 10 },
        &node.cache,
        &node.trips,
        800,
        5000,
    );
    assert!(matches!(solar_power, SignalValue::F64(w) if w > 50.0));

    let house_power = eval_derived(
        DerivedId::DcPower { element: 11 },
        &node.cache,
        &node.trips,
        800,
        5000,
    );
    assert!(matches!(house_power, SignalValue::F64(w) if w.abs() > 1.0));

    // Queue charge reset for element 11 and deliver to sim
    assert!(node.queue_battery_charge_reset(11));
    let tx = node.drain_tx_frames();
    assert!(!tx.is_empty());
    for f in tx {
        sim.handle_rx(f.id(), f.data());
    }

    // Next sim emission reflects reset charge near 0 Ah (dropped from +125 Ah)
    let frames = sim.step(100);
    for f in frames {
        node.on_frame(f.id(), f.data(), 900);
    }
    let charge = node
        .cache
        .get_fresh(&SignalKey::new(SignalId::CanotTotalCharge, 11), 900, 5000)
        .unwrap();
    let ah = match charge.value {
        SignalValue::F64(coulombs) => coulombs / 3600.0,
        other => panic!("expected F64 coulombs, got {other:?}"),
    };
    approx(ah, 0.0, 0.01);

    let cfg = ConsoleConfig::default_battery();
    let fmt = format_reading(
        &iso11783_data::decode::SignalReading {
            signal: SignalId::CanotTotalCharge,
            instance: 11,
            value: charge.value,
        },
        &cfg.unit_profile,
    )
    .unwrap();
    // Auto-SI formats -0.000060 Ah as ~ -60 uAh
    assert!(fmt.value.abs() < 500.0);
}

#[test]
fn listen_only_suppresses_tx_and_active_answers_product_info() {
    let mut passive = ConsoleBusNode::new(1, BusMode::ListenOnly, 5000);
    passive.tick(300, 300);
    assert!(passive.drain_tx_frames().is_empty());
    assert!(passive.claimed_address().is_none());

    // ISO Request for Product Info (126996) must emit nothing in ListenOnly
    let req_id = new_id(pgn::REQUEST, 0x20, 0xFF, 6).unwrap();
    let req_payload = pgn::encode(pgn::PRODUCT_INFO);
    passive.on_frame(req_id, &req_payload, 310);
    assert!(passive.drain_tx_frames().is_empty());

    // Switch to Active, wait claim window (~700 ms), and verify Product Info Fast-Packet response
    passive.set_bus_mode(BusMode::Active);
    for i in 0..7u64 {
        passive.tick(100, 310 + (i + 1) * 100);
    }
    let claim_tx = passive.drain_tx_frames();
    assert!(!claim_tx.is_empty());
    assert!(passive.claimed_address().is_some());

    passive.on_frame(req_id, &req_payload, 1020);
    let resp_tx = passive.drain_tx_frames();
    assert!(!resp_tx.is_empty());
    assert_eq!(resp_tx[0].id().pgn(), pgn::PRODUCT_INFO);
}

#[test]
fn page_layout_validation_and_json_persistence_round_trip() {
    let mut page = PageConfig::new("Test", 4, 3);
    page.add_tile(TileConfig::signal(0, 0, 2, 1, SignalId::EngineRpm, 0))
        .unwrap();
    // Overlapping tile rejected
    assert_eq!(
        page.add_tile(TileConfig::signal(1, 0, 1, 1, SignalId::Sog, 0)),
        Err(LayoutError::Overlap)
    );
    // Out-of-bounds rejected
    assert_eq!(
        page.add_tile(TileConfig::signal(3, 0, 2, 1, SignalId::Sog, 0)),
        Err(LayoutError::OutOfBounds)
    );
    // Zero span rejected
    assert_eq!(
        page.add_tile(TileConfig::signal(2, 0, 0, 1, SignalId::Sog, 0)),
        Err(LayoutError::ZeroSpan)
    );

    let unique = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap()
        .as_nanos();
    let dir = std::env::temp_dir().join(format!("console_core_test_{unique}"));
    let mut store = ConfigStore::new(StdFsStore::new(&dir));

    let mut cfg = ConsoleConfig::default_boat();
    cfg.system.active_profile = AppProfile::Boat;
    cfg.system.bus_mode = BusMode::ListenOnly;
    cfg.pages[0].tiles[0].source = DataSource::Derived(DerivedId::TripDistance);
    store.save_console_config(&cfg).unwrap();

    let mut trip = console_core::TripAccumulators::new();
    trip.fuel_used_m3 = 0.0125;
    trip.distance_m = 42_000.0;
    trip.engine_run_s = 3600.0;
    store.save_trip(&mut trip, 120_000).unwrap();

    let loaded_cfg = store.load_console_config_or_default();
    let loaded_trip = store.load_trip_or_default(120_000);
    assert_eq!(loaded_cfg, cfg);
    approx(loaded_trip.fuel_used_m3, 0.0125, 1e-12);
    approx(loaded_trip.distance_m, 42_000.0, 1e-9);

    let _ = std::fs::remove_dir_all(&dir);
    let _ = ProcessData::new(Command::Value, 10, DDI_PROP_TOTAL_CHARGE, 0);
}
