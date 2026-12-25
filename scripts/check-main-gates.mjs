#!/usr/bin/env node
// Refuses a tag release unless CI concluded success on main's push of the tagged sha.
// A tag starts Release, and CI runs on pushes to branches only, so a sha that failed on
// main would otherwise reach crates.io.
//
// Usage: GITHUB_REPOSITORY=owner/name node scripts/check-main-gates.mjs <sha>
// It reads GH_TOKEN, which needs `actions: read`.

import { execFileSync } from 'node:child_process';

const GATE = 'ci.yml';
const APPEAR_WAIT_S = 600;
const MAX_WAIT_S = 7200;
const POLL_S = 30;

const sha = process.argv[2];
const repo = process.env.GITHUB_REPOSITORY;
if (!sha || !repo) {
  console.error('usage: GITHUB_REPOSITORY=owner/name node scripts/check-main-gates.mjs <sha>');
  process.exit(2);
}

function newestRun() {
  const json = execFileSync(
    'gh',
    ['api', `repos/${repo}/actions/workflows/${GATE}/runs?head_sha=${sha}&event=push&branch=main&per_page=100`],
    { encoding: 'utf8' }
  );
  const runs = JSON.parse(json).workflow_runs ?? [];
  return runs.sort((a, b) => Date.parse(b.created_at) - Date.parse(a.created_at))[0];
}

function refuse(line) {
  console.error(`::error::${line}`);
  process.exit(1);
}

for (let waited = 0; ; waited += POLL_S) {
  const run = newestRun();
  if (run?.status === 'completed') {
    if (run.conclusion !== 'success') refuse(`${GATE} run ${run.html_url} concluded ${run.conclusion}`);
    console.log(`${GATE} passed on main for ${sha}.`);
    process.exit(0);
  }
  if (!run && waited >= APPEAR_WAIT_S) refuse(`${GATE} has no push run on main for ${sha}.`);
  if (waited >= MAX_WAIT_S) refuse(`${GATE} is still running on main for ${sha}.`);
  await new Promise((resolve) => setTimeout(resolve, POLL_S * 1000));
}
