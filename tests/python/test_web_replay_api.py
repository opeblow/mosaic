from __future__ import annotations

from web.server import experiment_key, find_record, public_record, records, replay_data


def test_experiment_listing_uses_recorded_campaign_outputs() -> None:
    rows = records()
    assert len(rows) == 65
    d5 = next(
        row
        for row in rows
        if row["variant"] == "full_system_native"
        and row["scenario_id"] == "D5_emergency_braking"
        and row["seed"] == 105
    )
    public = public_record(d5)
    assert public["evaluation_mode"] == "closed_loop"
    assert public["actual_execution_provenance"]["actual_execution_mode"] == "native"
    assert experiment_key(find_record(public["id"])) == public["id"]


def test_replay_exposes_actual_subsystem_output_at_recorded_timestamp() -> None:
    row = next(
        row
        for row in records()
        if row["variant"] == "full_system_native"
        and row["scenario_id"] == "D1_bus_occluded_pedestrian"
        and row["seed"] == 101
    )
    replay = replay_data(experiment_key(row))
    assert len(replay["frames"]) == row["num_frames"]
    frame = replay["frames"][11]
    assert frame["timestamp_s"] == row["duration_s"] * frame["frame_id"] / (row["num_frames"] - 1)
    assert frame["ego"]["pose"]["x_m"] != replay["frames"][0]["ego"]["pose"]["x_m"]
    assert frame["world_state"] is not None
    assert frame["risk"] is not None
    assert frame["predictions"]
    assert frame["plan"]["selected_id"]
    assert frame["safety_verdict"] is not None


def test_open_loop_replay_does_not_invent_autonomy_outputs() -> None:
    row = next(
        row
        for row in records()
        if row["variant"] == "full_system_native"
        and row["scenario_id"] == "S2_lead_vehicle_brake"
        and row["seed"] == 42
    )
    replay = replay_data(experiment_key(row))
    frame = replay["frames"][0]
    assert row["autonomy_mode"] == "open_loop"
    assert frame["risk"] is None
    assert frame["world_state"] is None
    assert frame["predictions"] == []
    assert frame["safety_verdict"] is None


def test_safety_disabled_replay_keeps_missing_verdict_missing() -> None:
    row = next(
        row
        for row in records()
        if row["variant"] == "safety_disabled_sim_only"
        and row["scenario_id"] == "D5_emergency_braking"
        and row["seed"] == 105
    )
    replay = replay_data(experiment_key(row))
    assert replay["experiment"]["evaluation_mode"] == "closed_loop"
    assert all(frame["safety_verdict"] is None for frame in replay["frames"])
