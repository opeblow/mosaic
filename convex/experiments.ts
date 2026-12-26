import { v } from "convex/values";
import type { DataModelFromSchemaDefinition, GenericMutationCtx, GenericQueryCtx } from "convex/server";
import { action, mutation, query } from "./_generated/server";
import type { Doc } from "./_generated/dataModel";
import schema from "./schema";

const nativeMode = v.union(
  v.literal("auto"),
  v.literal("native"),
  v.literal("python"),
);

const errorInfo = v.object({
  stage: v.string(),
  exceptionType: v.string(),
  message: v.string(),
  tracebackExcerpt: v.optional(v.string()),
});

const runtimeInfo = v.object({
  mean_tick_ms: v.number(),
  p95_tick_ms: v.number(),
  max_tick_ms: v.number(),
  wall_time_ms: v.number(),
});

const allowedStatusTransitions: Record<string, readonly string[]> = {
  registered: ["running", "failed", "interrupted"],
  running: ["completed", "failed", "interrupted"],
  completed: [],
  failed: [],
  interrupted: [],
};

function assertNonEmpty(value: string, field: string) {
  if (!value.trim()) {
    throw new Error(`${field} must not be empty`);
  }
}

function assertValidMetrics(metrics: Record<string, number>) {
  for (const [key, val] of Object.entries(metrics)) {
    assertNonEmpty(key, "metrics key");
    if (!Number.isFinite(val)) {
      throw new Error(`metric ${key} must be finite`);
    }
  }
}

async function requireByStableId(
  ctx: QueryCtx | MutationCtx,
  stableId: string,
): Promise<Doc<"experiments">> {
  const doc = await ctx.db
    .query("experiments")
    .withIndex("by_stable_id", (q) => q.eq("stableId", stableId))
    .unique();
  if (!doc) {
    throw new Error(`experiment not found: ${stableId}`);
  }
  return doc;
}

type DataModel = DataModelFromSchemaDefinition<typeof schema>;
type QueryCtx = GenericQueryCtx<DataModel>;
type MutationCtx = GenericMutationCtx<DataModel>;

export const registerExperiment = mutation({
  args: {
    stableId: v.string(),
    runId: v.string(),
    scenarioId: v.string(),
    scenarioName: v.optional(v.string()),
    seed: v.number(),
    configHash: v.string(),
    mode: v.union(v.literal("open_loop"), v.literal("closed_loop")),
    nativeMode: v.union(v.literal("auto"), v.literal("native"), v.literal("python")),
    timestamp: v.number(),
  },
  returns: v.object({
    experimentId: v.id("experiments"),
    stableId: v.string(),
    created: v.boolean(),
    attempts: v.number(),
  }),
  handler: async (ctx, args) => {
    assertNonEmpty(args.stableId, "stableId");
    assertNonEmpty(args.runId, "runId");
    assertNonEmpty(args.scenarioId, "scenarioId");
    assertNonEmpty(args.configHash, "configHash");
    if (!Number.isInteger(args.seed)) {
      throw new Error("seed must be an integer");
    }
    if (!Number.isFinite(args.timestamp)) {
      throw new Error("timestamp must be finite");
    }

    const existing = await ctx.db
      .query("experiments")
      .withIndex("by_stable_id", (q) => q.eq("stableId", args.stableId))
      .unique();

    if (existing) {
      if (
        existing.runId !== args.runId ||
        existing.scenarioId !== args.scenarioId ||
        existing.seed !== args.seed ||
        existing.configHash !== args.configHash
      ) {
        throw new Error(`stableId ${args.stableId} conflicts with existing experiment identity`);
      }
      await ctx.db.patch(existing._id, {
        attempts: existing.attempts + 1,
        updatedAt: args.timestamp,
      });
      return {
        experimentId: existing._id,
        stableId: existing.stableId,
        created: false,
        attempts: existing.attempts + 1,
      };
    }

    const experimentId = await ctx.db.insert("experiments", {
      stableId: args.stableId,
      runId: args.runId,
      scenarioId: args.scenarioId,
      scenarioName: args.scenarioName,
      seed: args.seed,
      configHash: args.configHash,
      status: "registered",
      mode: args.mode,
      nativeMode: args.nativeMode,
      createdAt: args.timestamp,
      updatedAt: args.timestamp,
      attempts: 1,
    });

    await ctx.db.insert("execution_status", {
      experimentId,
      stableId: args.stableId,
      status: "registered",
      stage: "registration",
      message: "experiment registered",
      timestamp: args.timestamp,
    });

    return { experimentId, stableId: args.stableId, created: true, attempts: 1 };
  },
});

export const recordConfig = mutation({
  args: {
    stableId: v.string(),
    scenarioId: v.string(),
    scenarioName: v.optional(v.string()),
    configHash: v.string(),
    seed: v.number(),
    mode: v.union(v.literal("open_loop"), v.literal("closed_loop")),
    predictionModel: v.optional(v.string()),
    memoryEnabled: v.optional(v.boolean()),
    safetyMonitorEnabled: v.optional(v.boolean()),
    desiredSpeedMS: v.optional(v.number()),
    nativeMode: v.union(v.literal("auto"), v.literal("native"), v.literal("python")),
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
  },
  returns: v.object({ configId: v.id("experiment_configs"), created: v.boolean() }),
  handler: async (ctx, args) => {
    const exp = await requireByStableId(ctx, args.stableId);
    if (exp.configHash !== args.configHash || exp.scenarioId !== args.scenarioId || exp.seed !== args.seed) {
      throw new Error("config identity does not match registered experiment");
    }
    const existing = await ctx.db
      .query("experiment_configs")
      .withIndex("by_experiment", (q) => q.eq("experimentId", exp._id))
      .unique();
    if (existing) {
      if (existing.configHash !== args.configHash) {
        throw new Error("cannot overwrite recorded config with a different hash");
      }
      return { configId: existing._id, created: false };
    }
    const configId = await ctx.db.insert("experiment_configs", {
      experimentId: exp._id,
      stableId: args.stableId,
      scenarioId: args.scenarioId,
      scenarioName: args.scenarioName,
      configHash: args.configHash,
      seed: args.seed,
      mode: args.mode,
      predictionModel: args.predictionModel,
      memoryEnabled: args.memoryEnabled,
      safetyMonitorEnabled: args.safetyMonitorEnabled,
      desiredSpeedMS: args.desiredSpeedMS,
      nativeMode: args.nativeMode,
      config: args.config,
      host: args.host,
      recordedAt: args.recordedAt,
    });
    return { configId, created: true };
  },
});

export const upsertScenarioMetadata = mutation({
  args: {
    scenarioId: v.string(),
    scenarioName: v.optional(v.string()),
    description: v.optional(v.string()),
    configHash: v.string(),
    tags: v.array(v.string()),
    timestamp: v.number(),
  },
  returns: v.object({ scenarioDocId: v.id("scenario_metadata"), created: v.boolean() }),
  handler: async (ctx, args) => {
    assertNonEmpty(args.scenarioId, "scenarioId");
    assertNonEmpty(args.configHash, "configHash");
    const existing = await ctx.db
      .query("scenario_metadata")
      .withIndex("by_scenario_id", (q) => q.eq("scenarioId", args.scenarioId))
      .unique();
    if (existing) {
      await ctx.db.patch(existing._id, {
        scenarioName: args.scenarioName ?? existing.scenarioName,
        description: args.description ?? existing.description,
        configHash: args.configHash,
        tags: args.tags,
        updatedAt: args.timestamp,
      });
      return { scenarioDocId: existing._id, created: false };
    }
    const scenarioDocId = await ctx.db.insert("scenario_metadata", {
      scenarioId: args.scenarioId,
      scenarioName: args.scenarioName,
      description: args.description,
      configHash: args.configHash,
      tags: args.tags,
      createdAt: args.timestamp,
      updatedAt: args.timestamp,
    });
    return { scenarioDocId, created: true };
  },
});

export const updateStatus = mutation({
  args: {
    stableId: v.string(),
    status: v.union(
      v.literal("registered"),
      v.literal("running"),
      v.literal("completed"),
      v.literal("failed"),
      v.literal("interrupted"),
    ),
    stage: v.string(),
    message: v.optional(v.string()),
    timestamp: v.number(),
  },
  returns: v.object({ statusId: v.id("execution_status"), transitioned: v.boolean() }),
  handler: async (ctx, args) => {
    const exp = await requireByStableId(ctx, args.stableId);
    assertNonEmpty(args.stage, "stage");
    if (exp.status === args.status) {
      const latest = await ctx.db
        .query("execution_status")
        .withIndex("by_experiment", (q) => q.eq("experimentId", exp._id))
        .order("desc")
        .first();
      if (!latest || latest.status !== args.status) {
        throw new Error(`status history is inconsistent for ${args.stableId}`);
      }
      return { statusId: latest._id, transitioned: false };
    }
    if (!allowedStatusTransitions[exp.status]?.includes(args.status)) {
      throw new Error(`invalid status transition ${exp.status} -> ${args.status}`);
    }
    let completionMetrics: Doc<"simulation_metrics"> | null = null;
    if (args.status === "completed") {
      completionMetrics = await ctx.db
        .query("simulation_metrics")
        .withIndex("by_experiment", (q) => q.eq("experimentId", exp._id))
        .unique();
      if (!completionMetrics) {
        throw new Error("cannot complete an experiment before metrics are published");
      }
    }
    const transitioned = exp.status !== args.status;
    if (transitioned) {
      await ctx.db.patch(exp._id, {
        status: args.status,
        startedAt: args.status === "running" ? (exp.startedAt ?? args.timestamp) : exp.startedAt,
        completedAt: args.status === "completed" ? args.timestamp : exp.completedAt,
        numFrames: args.status === "completed" ? completionMetrics!.numFrames : exp.numFrames,
        durationS: args.status === "completed" ? completionMetrics!.durationS : exp.durationS,
        updatedAt: args.timestamp,
      });
    }
    const statusId = await ctx.db.insert("execution_status", {
      experimentId: exp._id,
      stableId: args.stableId,
      status: args.status,
      stage: args.stage,
      message: args.message,
      timestamp: args.timestamp,
    });
    return { statusId, transitioned };
  },
});

export const publishMetrics = mutation({
  args: {
    stableId: v.string(),
    numFrames: v.number(),
    durationS: v.number(),
    metrics: v.record(v.string(), v.number()),
    warnings: v.array(v.string()),
    runtime: v.optional(runtimeInfo),
    metricsHash: v.string(),
    timestamp: v.number(),
  },
  returns: v.object({ metricsId: v.id("simulation_metrics"), created: v.boolean() }),
  handler: async (ctx, args) => {
    const exp = await requireByStableId(ctx, args.stableId);
    if (!Number.isInteger(args.numFrames) || args.numFrames < 0) {
      throw new Error("numFrames must be a non-negative integer");
    }
    if (!Number.isFinite(args.durationS) || args.durationS < 0) {
      throw new Error("durationS must be non-negative and finite");
    }
    assertNonEmpty(args.metricsHash, "metricsHash");
    assertValidMetrics(args.metrics);

    const existing = await ctx.db
      .query("simulation_metrics")
      .withIndex("by_experiment", (q) => q.eq("experimentId", exp._id))
      .unique();
    if (exp.status === "completed") {
      if (existing?.metricsHash === args.metricsHash) {
        return { metricsId: existing._id, created: false };
      }
      throw new Error("cannot publish new metrics for a completed experiment");
    }
    if (exp.status !== "running") {
      throw new Error(`cannot publish metrics for an experiment in ${exp.status} state`);
    }
    if (existing) {
      if (existing.metricsHash !== args.metricsHash) {
        throw new Error("conflicting metrics for an already published experiment");
      }
      return { metricsId: existing._id, created: false };
    }

    const metricsId = await ctx.db.insert("simulation_metrics", {
      experimentId: exp._id,
      stableId: args.stableId,
      scenarioId: exp.scenarioId,
      seed: exp.seed,
      configHash: exp.configHash,
      numFrames: args.numFrames,
      durationS: args.durationS,
      metrics: args.metrics,
      warningCount: args.warnings.length,
      warnings: args.warnings.slice(0, 50),
      runtime: args.runtime,
      metricsHash: args.metricsHash,
      recordedAt: args.timestamp,
    });
    return { metricsId, created: true };
  },
});

export const recordFailure = mutation({
  args: {
    stableId: v.string(),
    error: errorInfo,
    status: v.optional(
      v.union(v.literal("failed"), v.literal("interrupted")),
    ),
    timestamp: v.number(),
  },
  returns: v.object({
    errorId: v.optional(v.id("execution_errors")),
    created: v.boolean(),
    reason: v.optional(v.literal("already_terminal")),
  }),
  handler: async (ctx, args) => {
    const exp = await requireByStableId(ctx, args.stableId);
    assertNonEmpty(args.error.stage, "error.stage");
    assertNonEmpty(args.error.exceptionType, "error.exceptionType");
    assertNonEmpty(args.error.message, "error.message");

    const existing = await ctx.db
      .query("execution_errors")
      .withIndex("by_experiment", (q) => q.eq("experimentId", exp._id))
      .collect();
    const match = existing.find(
      (row) => row.stage === args.error.stage && row.message === args.error.message,
    );
    if (exp.status === "completed" || exp.status === "failed" || exp.status === "interrupted") {
      return { errorId: match?._id, created: false, reason: "already_terminal" as const };
    }
    if (match) {
      return { errorId: match._id, created: false };
    }

    const errorId = await ctx.db.insert("execution_errors", {
      experimentId: exp._id,
      stableId: args.stableId,
      stage: args.error.stage,
      exceptionType: args.error.exceptionType,
      message: args.error.message,
      tracebackExcerpt: args.error.tracebackExcerpt?.slice(0, 4000),
      timestamp: args.timestamp,
    });

    const terminalStatus = args.status ?? "failed";
    await ctx.db.patch(exp._id, {
      status: terminalStatus,
      error: args.error,
      updatedAt: args.timestamp,
    });
    await ctx.db.insert("execution_status", {
      experimentId: exp._id,
      stableId: args.stableId,
      status: terminalStatus,
      stage: args.error.stage,
      message: args.error.message.slice(0, 500),
      timestamp: args.timestamp,
    });
    return { errorId, created: true };
  },
});

export const registerArtifact = mutation({
  args: {
    stableId: v.string(),
    kind: v.string(),
    relativePath: v.string(),
    sha256: v.string(),
    sizeBytes: v.number(),
    storageId: v.optional(v.id("_storage")),
    timestamp: v.number(),
  },
  returns: v.object({ artifactId: v.id("experiment_artifacts"), created: v.boolean() }),
  handler: async (ctx, args) => {
    const exp = await requireByStableId(ctx, args.stableId);
    assertNonEmpty(args.kind, "kind");
    assertNonEmpty(args.relativePath, "relativePath");
    assertNonEmpty(args.sha256, "sha256");
    if (!Number.isInteger(args.sizeBytes) || args.sizeBytes < 0) {
      throw new Error("sizeBytes must be a non-negative integer");
    }
    const existing = await ctx.db
      .query("experiment_artifacts")
      .withIndex("by_experiment_kind", (q) =>
        q.eq("experimentId", exp._id).eq("kind", args.kind),
      )
      .collect();
    const match = existing.find((row) => row.relativePath === args.relativePath);
    if (match) {
      return { artifactId: match._id, created: false };
    }
    const artifactId = await ctx.db.insert("experiment_artifacts", {
      experimentId: exp._id,
      stableId: args.stableId,
      kind: args.kind,
      relativePath: args.relativePath,
      sha256: args.sha256,
      sizeBytes: args.sizeBytes,
      storageId: args.storageId,
      recordedAt: args.timestamp,
    });
    return { artifactId, created: true };
  },
});

export const getExperiment = query({
  args: { stableId: v.string() },
  returns: v.union(
    v.null(),
    v.object({
      experiment: v.any(),
      config: v.union(v.null(), v.any()),
      statusHistory: v.array(v.any()),
      metrics: v.union(v.null(), v.any()),
      artifacts: v.array(v.any()),
      errors: v.array(v.any()),
    }),
  ),
  handler: async (ctx, args) => {
    const exp = await ctx.db
      .query("experiments")
      .withIndex("by_stable_id", (q) => q.eq("stableId", args.stableId))
      .unique();
    if (!exp) {
      return null;
    }
    const config = await ctx.db
      .query("experiment_configs")
      .withIndex("by_experiment", (q) => q.eq("experimentId", exp._id))
      .unique();
    const statusHistory = await ctx.db
      .query("execution_status")
      .withIndex("by_experiment", (q) => q.eq("experimentId", exp._id))
      .collect();
    const metrics = await ctx.db
      .query("simulation_metrics")
      .withIndex("by_experiment", (q) => q.eq("experimentId", exp._id))
      .unique();
    const artifacts = await ctx.db
      .query("experiment_artifacts")
      .withIndex("by_experiment", (q) => q.eq("experimentId", exp._id))
      .collect();
    const errors = await ctx.db
      .query("execution_errors")
      .withIndex("by_experiment", (q) => q.eq("experimentId", exp._id))
      .collect();
    return { experiment: exp, config: config ?? null, statusHistory, metrics: metrics ?? null, artifacts, errors };
  },
});

export const getMetrics = query({
  args: { stableId: v.string() },
  returns: v.union(v.null(), v.any()),
  handler: async (ctx, args) => {
    const exp = await ctx.db
      .query("experiments")
      .withIndex("by_stable_id", (q) => q.eq("stableId", args.stableId))
      .unique();
    if (!exp) {
      return null;
    }
    return await ctx.db
      .query("simulation_metrics")
      .withIndex("by_experiment", (q) => q.eq("experimentId", exp._id))
      .unique();
  },
});

export const listExperiments = query({
  args: {
    scenarioId: v.optional(v.string()),
    status: v.optional(
      v.union(
        v.literal("registered"),
        v.literal("running"),
        v.literal("completed"),
        v.literal("failed"),
        v.literal("interrupted"),
      ),
    ),
    limit: v.optional(v.number()),
  },
  returns: v.array(v.any()),
  handler: async (ctx, args) => {
    const limit = Math.min(Math.max(args.limit ?? 25, 1), 100);
    let rows: Doc<"experiments">[];
    if (args.scenarioId !== undefined) {
      rows = await ctx.db
        .query("experiments")
        .withIndex("by_scenario", (q) => q.eq("scenarioId", args.scenarioId!))
        .order("desc")
        .take(limit);
    } else if (args.status !== undefined) {
      rows = await ctx.db
        .query("experiments")
        .withIndex("by_status", (q) => q.eq("status", args.status!))
        .order("desc")
        .take(limit);
    } else {
      rows = await ctx.db.query("experiments").order("desc").take(limit);
    }
    return rows;
  },
});

export const listScenarioMetadata = query({
  args: { limit: v.optional(v.number()) },
  returns: v.array(v.any()),
  handler: async (ctx, args) => {
    const limit = Math.min(Math.max(args.limit ?? 50, 1), 100);
    return await ctx.db.query("scenario_metadata").order("desc").take(limit);
  },
});

export const generateUploadUrl = action({
  args: {},
  returns: v.string(),
  handler: async (ctx) => await ctx.storage.generateUploadUrl(),
});
