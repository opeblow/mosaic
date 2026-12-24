/// <reference types="vite/client" />

import { convexTest } from "convex-test";
import { describe, expect, it } from "vitest";
import { api } from "./_generated/api";
import schema from "./schema";

const modules = import.meta.glob("./**/*.ts");

function newTest() {
  return convexTest(schema, modules);
}

async function registerAndStart(t: ReturnType<typeof newTest>, stableId: string) {
  await t.mutation(api.experiments.registerExperiment, {
    stableId,
    runId: `run_${stableId}`,
    scenarioId: "D1_test",
    seed: 17,
    configHash: "config-hash",
    mode: "closed_loop",
    nativeMode: "auto",
    timestamp: 1000,
  });
  await t.mutation(api.experiments.updateStatus, {
    stableId,
    status: "running",
    stage: "simulation",
    timestamp: 1100,
  });
}

function metricArgs(stableId: string, metricsHash = "metrics-hash") {
  return {
    stableId,
    numFrames: 10,
    durationS: 1,
    metrics: { collision_count: 0 },
    warnings: [],
    metricsHash,
    timestamp: 1200,
  };
}

async function getStatus(t: ReturnType<typeof newTest>, stableId: string) {
  const record = await t.query(api.experiments.getExperiment, { stableId });
  if (!record) throw new Error("expected experiment record");
  return record;
}

describe("experiment lifecycle and metrics", () => {
  it("publishes metrics for running without completing the experiment", async () => {
    const t = newTest();
    await registerAndStart(t, "metrics-running");
    const result = await t.mutation(
      api.experiments.publishMetrics,
      metricArgs("metrics-running"),
    );
    expect(result.created).toBe(true);
    expect((await getStatus(t, "metrics-running")).experiment.status).toBe("running");
  });

  it("rejects metrics for interrupted experiments and preserves interruption", async () => {
    const t = newTest();
    await registerAndStart(t, "metrics-interrupted");
    await t.mutation(api.experiments.updateStatus, {
      stableId: "metrics-interrupted",
      status: "interrupted",
      stage: "signal",
      timestamp: 1150,
    });
    await expect(
      t.mutation(api.experiments.publishMetrics, metricArgs("metrics-interrupted")),
    ).rejects.toThrow("cannot publish metrics");
    expect((await getStatus(t, "metrics-interrupted")).experiment.status).toBe("interrupted");
  });

  it("rejects metrics for failed experiments and preserves failure", async () => {
    const t = newTest();
    await registerAndStart(t, "metrics-failed");
    await t.mutation(api.experiments.recordFailure, {
      stableId: "metrics-failed",
      error: { stage: "simulation", exceptionType: "Error", message: "failed" },
      status: "failed",
      timestamp: 1150,
    });
    await expect(
      t.mutation(api.experiments.publishMetrics, metricArgs("metrics-failed")),
    ).rejects.toThrow("cannot publish metrics");
    expect((await getStatus(t, "metrics-failed")).experiment.status).toBe("failed");
  });

  it("requires metrics before completion and makes duplicate completion idempotent", async () => {
    const t = newTest();
    await registerAndStart(t, "metrics-complete");
    await expect(
      t.mutation(api.experiments.updateStatus, {
        stableId: "metrics-complete",
        status: "completed",
        stage: "too-early",
        timestamp: 1150,
      }),
    ).rejects.toThrow("before metrics are published");

    await t.mutation(api.experiments.publishMetrics, metricArgs("metrics-complete"));
    const first = await t.mutation(api.experiments.updateStatus, {
      stableId: "metrics-complete",
      status: "completed",
      stage: "metrics_published",
      timestamp: 1300,
    });
    const duplicate = await t.mutation(api.experiments.updateStatus, {
      stableId: "metrics-complete",
      status: "completed",
      stage: "duplicate",
      timestamp: 1400,
    });
    expect(first.transitioned).toBe(true);
    expect(duplicate.transitioned).toBe(false);
    expect(duplicate.statusId).toBe(first.statusId);
    const record = await getStatus(t, "metrics-complete");
    expect(record.experiment.status).toBe("completed");
    expect(record.statusHistory.filter((row) => row.status === "completed")).toHaveLength(1);

    const retry = await t.mutation(
      api.experiments.publishMetrics,
      metricArgs("metrics-complete"),
    );
    expect(retry.created).toBe(false);
    await expect(
      t.mutation(api.experiments.publishMetrics, metricArgs("metrics-complete", "changed")),
    ).rejects.toThrow("cannot publish new metrics for a completed experiment");
  });

  it("rejects invalid transitions and keeps terminal status on duplicate registration", async () => {
    const t = newTest();
    await t.mutation(api.experiments.registerExperiment, {
      stableId: "invalid-transitions",
      runId: "run_invalid-transitions",
      scenarioId: "D1_test",
      seed: 17,
      configHash: "config-hash",
      mode: "closed_loop",
      nativeMode: "auto",
      timestamp: 1000,
    });
    await expect(
      t.mutation(api.experiments.updateStatus, {
        stableId: "invalid-transitions",
        status: "completed",
        stage: "invalid",
        timestamp: 1050,
      }),
    ).rejects.toThrow("invalid status transition");

    await registerAndStart(t, "retry-failed");
    await t.mutation(api.experiments.recordFailure, {
      stableId: "retry-failed",
      error: { stage: "simulation", exceptionType: "Error", message: "failed" },
      status: "failed",
      timestamp: 1150,
    });
    const retry = await t.mutation(api.experiments.registerExperiment, {
      stableId: "retry-failed",
      runId: "run_retry-failed",
      scenarioId: "D1_test",
      seed: 17,
      configHash: "config-hash",
      mode: "closed_loop",
      nativeMode: "auto",
      timestamp: 1300,
    });
    expect(retry.created).toBe(false);
    expect((await getStatus(t, "retry-failed")).experiment.status).toBe("failed");
  });

  it("does not allow a terminal failure state to be overwritten by completion", async () => {
    const t = newTest();
    await registerAndStart(t, "terminal-transition");
    await t.mutation(api.experiments.publishMetrics, metricArgs("terminal-transition"));
    await t.mutation(api.experiments.updateStatus, {
      stableId: "terminal-transition",
      status: "interrupted",
      stage: "signal",
      timestamp: 1250,
    });
    await expect(
      t.mutation(api.experiments.updateStatus, {
        stableId: "terminal-transition",
        status: "completed",
        stage: "late-completion",
        timestamp: 1300,
      }),
    ).rejects.toThrow("invalid status transition");
    expect((await getStatus(t, "terminal-transition")).experiment.status).toBe("interrupted");
  });

  it("serializes concurrent completion and interruption without changing terminal state later", async () => {
    const t = newTest();
    await registerAndStart(t, "concurrent-terminal");
    await t.mutation(api.experiments.publishMetrics, metricArgs("concurrent-terminal"));
    const results = await Promise.allSettled([
      t.mutation(api.experiments.updateStatus, {
        stableId: "concurrent-terminal",
        status: "completed",
        stage: "completion",
        timestamp: 1300,
      }),
      t.mutation(api.experiments.updateStatus, {
        stableId: "concurrent-terminal",
        status: "interrupted",
        stage: "signal",
        timestamp: 1300,
      }),
    ]);
    expect(results.filter((result) => result.status === "fulfilled")).toHaveLength(1);
    expect(results.filter((result) => result.status === "rejected")).toHaveLength(1);
    const terminal = (await getStatus(t, "concurrent-terminal")).experiment.status;
    expect(["completed", "interrupted"]).toContain(terminal);
    await expect(
      t.mutation(api.experiments.updateStatus, {
        stableId: "concurrent-terminal",
        status: terminal === "completed" ? "interrupted" : "completed",
        stage: "late-race",
        timestamp: 1400,
      }),
    ).rejects.toThrow("invalid status transition");
  });
});
