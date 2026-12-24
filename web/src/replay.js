/** @typedef {{x_m:number,y_m:number,yaw_rad?:number}} Pose */
/** @typedef {{timestamp_s:number,ego:{pose:Pose,speed_m_s:number},agents:Array<{id:string,pose:Pose,velocity:{vx_m_s:number,vy_m_s:number}}>,tracks:Array<{track_id:string,state_mean:number[]}>,predictions:Array<unknown>,plan:unknown}} ReplayFrame */

/** Find the two recorded frames around a requested simulation time. */
export function bracketFrames(frames, timeS) {
  if (!frames.length) return { left: null, right: null, alpha: 0 };
  if (timeS <= frames[0].timestamp_s) return { left: frames[0], right: frames[0], alpha: 0 };
  const last = frames.at(-1);
  if (timeS >= last.timestamp_s) return { left: last, right: last, alpha: 0 };
  let low = 0;
  let high = frames.length - 1;
  while (high - low > 1) {
    const mid = (low + high) >> 1;
    if (frames[mid].timestamp_s <= timeS) low = mid;
    else high = mid;
  }
  const left = frames[low];
  const right = frames[high];
  const span = right.timestamp_s - left.timestamp_s;
  return { left, right, alpha: span > 0 ? (timeS - left.timestamp_s) / span : 0 };
}

const mix = (a, b, t) => a + (b - a) * t;

/** Interpolate only measured positions between adjacent recorded timestamps.
 * Subsystem decisions, tracks, predictions and risks remain from the left frame.
 */
export function interpolateReplay(frames, timeS) {
  const { left, right, alpha } = bracketFrames(frames, timeS);
  if (!left) return null;
  const pose = (a, b) => ({
    ...a,
    x_m: mix(a.x_m, b.x_m, alpha),
    y_m: mix(a.y_m, b.y_m, alpha),
    yaw_rad: mix(a.yaw_rad ?? 0, b.yaw_rad ?? 0, alpha),
  });
  const rightAgents = new Map((right.agents ?? []).map((agent) => [agent.id, agent]));
  const agents = (left.agents ?? []).map((agent) => {
    const next = rightAgents.get(agent.id);
    return next ? { ...agent, pose: pose(agent.pose, next.pose) } : agent;
  });
  const ego = {
    ...left.ego,
    pose: pose(left.ego.pose, right.ego.pose),
    speed_m_s: mix(left.ego.speed_m_s, right.ego.speed_m_s, alpha),
  };
  return {
    ...left,
    timestamp_s: timeS,
    ego,
    agents,
    interpolation: alpha,
  };
}

/** Convert an actual range/bearing observation to a world position for drawing. */
export function observationWorldPosition(sensor, observation) {
  const origin = sensor.mount_pose;
  const angle = (origin.yaw_rad ?? 0) + observation.bearing_rad;
  return {
    x_m: origin.x_m + Math.cos(angle) * observation.range_m,
    y_m: origin.y_m + Math.sin(angle) * observation.range_m,
  };
}
