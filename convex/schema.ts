import { defineSchema, defineTable } from "convex/server";
import { v } from "convex/values";

export const experimentStatus = v.union(
  v.literal("registered"),
  v.literal("running"),
  v.literal("completed"),
  v.literal("failed"),
  v.literal("interrupted"),
);

export const nativeMode = v.union(
  v.literal("auto"),
  v.literal("native"),
  v.literal("python"),
);

export const autonomyMode = v.union(
  v.literal("open_loop"),
  v.literal("closed_loop"),
);

const errorInfo = v.object({
  stage: v.string(),
  exceptionType: v.string(),
  message: v.string(),
  tracebackExcerpt: v.optional(v.string()),
});

export default defineSchema({
  experiments: defineTable({
    stableId: v.string(),
    runId: v.string(),
    scenarioId: v.string(),
    scenarioName: v.optional(v.string()),
    seed: v.number(),
    configHash: v.string(),
    status: experimentStatus,
    mode: autonomyMode,
    nativeMode: nativeMode,
    createdAt: v.number(),
    updatedAt: v.number(),
    startedAt: v.optional(v.number()),
    completedAt: v.optional(v.number()),
    numFrames: v.optional(v.number()),
    durationS: v.optional(v.number()),
    attempts: v.number(),
    error: v.optional(errorInfo),
  })
    .index("by_stable_id", ["stableId"])
    .index("by_scenario", ["scenarioId"])
    .index("by_status", ["status"]),

  experiment_configs: defineTable({
    experimentId: v.id("experiments"),
    stableId: v.string(),
    scenarioId: v.string(),
    scenarioName: v.optional(v.string()),
    configHash: v.string(),
    seed: v.number(),
    mode: autonomyMode,
    predictionModel: v.optional(v.string()),
    memoryEnabled: v.optional(v.boolean()),
    safetyMonitorEnabled: v.optional(v.boolean()),
    desiredSpeedMS: v.optional(v.number()),
    nativeMode: nativeMode,
    config: v.record(v.string(), v.any()),
    host: v.object({
      platform: v.string(),
      pythonVersion: v.string(),
      nativeVersion: v.optional(v.string()),
      executionProvider: v.optional(v.union(v.literal("local"), v.literal("daytona"))),
      sandboxId: v.optional(v.string()),
      requestedNativeMode: v.optional(nativeMode),
      actualExecutionMode: v.optional(
        v.union(
          v.literal("native"),
          v.literal("python"),
          v.literal("mixed"),
          v.literal("not_applicable"),
        ),
      ),
      nativeExtensionLoaded: v.optional(v.boolean()),
      nativeOperationsInvoked: v.optional(v.number()),
      pythonOperationsInvoked: v.optional(v.number()),
      pythonFallbackUsed: v.optional(v.boolean()),
      fallbackReason: v.optional(v.string()),
    }),
    recordedAt: v.number(),
  })
    .index("by_experiment", ["experimentId"])
    .index("by_stable_id", ["stableId"]),

  scenario_metadata: defineTable({
    scenarioId: v.string(),
    scenarioName: v.optional(v.string()),
    description: v.optional(v.string()),
    configHash: v.string(),
    tags: v.array(v.string()),
    createdAt: v.number(),
    updatedAt: v.number(),
  }).index("by_scenario_id", ["scenarioId"]),

  execution_status: defineTable({
    experimentId: v.id("experiments"),
    stableId: v.string(),
    status: experimentStatus,
    stage: v.string(),
    message: v.optional(v.string()),
    timestamp: v.number(),
  })
    .index("by_experiment", ["experimentId"])
    .index("by_stable_id", ["stableId"]),

  simulation_metrics: defineTable({
    experimentId: v.id("experiments"),
    stableId: v.string(),
    scenarioId: v.string(),
    seed: v.number(),
    configHash: v.string(),
    numFrames: v.number(),
    durationS: v.number(),
    metrics: v.record(v.string(), v.number()),
    warningCount: v.number(),
    warnings: v.array(v.string()),
    runtime: v.optional(
      v.object({
        mean_tick_ms: v.number(),
        p95_tick_ms: v.number(),
        max_tick_ms: v.number(),
        wall_time_ms: v.number(),
      }),
    ),
    metricsHash: v.string(),
    recordedAt: v.number(),
  })
    .index("by_experiment", ["experimentId"])
    .index("by_stable_id", ["stableId"]),

  experiment_artifacts: defineTable({
    experimentId: v.id("experiments"),
    stableId: v.string(),
    kind: v.string(),
    relativePath: v.string(),
    sha256: v.string(),
    sizeBytes: v.number(),
    storageId: v.optional(v.id("_storage")),
    recordedAt: v.number(),
  })
    .index("by_experiment", ["experimentId"])
    .index("by_stable_id", ["stableId"])
    .index("by_experiment_kind", ["experimentId", "kind"]),

  execution_errors: defineTable({
    experimentId: v.id("experiments"),
    stableId: v.string(),
    stage: v.string(),
    exceptionType: v.string(),
    message: v.string(),
    tracebackExcerpt: v.optional(v.string()),
    timestamp: v.number(),
  })
    .index("by_experiment", ["experimentId"])
    .index("by_stable_id", ["stableId"]),
});
