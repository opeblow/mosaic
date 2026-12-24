import test from "node:test";
import assert from "node:assert/strict";
import { bracketFrames, interpolateReplay, observationWorldPosition } from "../src/replay.js";

test("brackets recorded simulation time and clamps outside the replay", () => {
  const frames = [{ timestamp_s: 0 }, { timestamp_s: 0.1 }, { timestamp_s: 0.3 }];
  const middle = bracketFrames(frames, 0.2);
  assert.equal(middle.left, frames[1]);
  assert.equal(middle.right, frames[2]);
  assert.ok(Math.abs(middle.alpha - 0.5) < 1e-9);
  assert.equal(bracketFrames(frames, -2).left, frames[0]);
  assert.equal(bracketFrames(frames, 1).left, frames[2]);
});

test("interpolates recorded poses but does not synthesize subsystem decisions", () => {
  const frames = [
    { timestamp_s: 0, ego: { pose: { x_m: 0, y_m: 0 }, speed_m_s: 2 }, agents: [{ id: "a", pose: { x_m: 5, y_m: 0 } }], risk: { max_risk: 0.2 }, predictions: [{ positions_xy_m: [[5, 0]] }] },
    { timestamp_s: 1, ego: { pose: { x_m: 2, y_m: 0 }, speed_m_s: 4 }, agents: [{ id: "a", pose: { x_m: 7, y_m: 2 } }], risk: { max_risk: 0.8 }, predictions: [{ positions_xy_m: [[7, 2]] }] },
  ];
  const sample = interpolateReplay(frames, 0.5);
  assert.equal(sample.ego.pose.x_m, 1);
  assert.equal(sample.ego.speed_m_s, 3);
  assert.equal(sample.agents[0].pose.y_m, 1);
  assert.deepEqual(sample.risk, frames[0].risk);
  assert.deepEqual(sample.predictions, frames[0].predictions);
});

test("projects a sensor range/bearing observation using the recorded mount pose", () => {
  const p = observationWorldPosition(
    { mount_pose: { x_m: 10, y_m: 2, yaw_rad: 0 } },
    { range_m: 4, bearing_rad: Math.PI / 2 },
  );
  assert.ok(Math.abs(p.x_m - 10) < 1e-9);
  assert.ok(Math.abs(p.y_m - 6) < 1e-9);
});
