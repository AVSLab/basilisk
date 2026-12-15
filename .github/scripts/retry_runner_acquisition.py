# ISC License
#
# Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of Colorado at Boulder
#
# Permission to use, copy, modify, and/or distribute this software for any
# purpose with or without fee is hereby granted, provided that the above
# copyright notice and this permission notice appear in all copies.
#
# THE SOFTWARE IS PROVIDED "AS IS" AND THE AUTHOR DISCLAIMS ALL WARRANTIES
# WITH REGARD TO THIS SOFTWARE INCLUDING ALL IMPLIED WARRANTIES OF
# MERCHANTABILITY AND FITNESS. IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR
# ANY SPECIAL, DIRECT, INDIRECT, OR CONSEQUENTIAL DAMAGES OR ANY DAMAGES
# WHATSOEVER RESULTING FROM LOSS OF USE, DATA OR PROFITS, WHETHER IN AN
# ACTION OF CONTRACT, NEGLIGENCE OR OTHER TORTIOUS ACTION, ARISING OUT OF
# OR IN CONNECTION WITH THE USE OR PERFORMANCE OF THIS SOFTWARE.

"""Retry PR workflows only when every failed job missed its hosted runner."""

import json
import os
from pathlib import Path
import subprocess
import time


PR_WORKFLOW = ".github/workflows/pull-request.yml"
CANARY_WORKFLOW = ".github/workflows/canary.yml"
ACQUISITION_ERROR = "The job was not acquired by Runner of type hosted even after multiple attempts"
MAX_ATTEMPTS = 3  # Includes the original run and any manual retries.
POLL_SECONDS = 60  # [s]
DISCOVERY_SECONDS = 5 * 60  # [s]
METADATA_GRACE_SECONDS = 3 * 60  # [s]
API_TIMEOUT_SECONDS = 15  # [s]
WATCH_SECONDS = 3 * 60 * 60  # [s]
READ_ERRORS = (subprocess.SubprocessError, json.JSONDecodeError)


def get(endpoint):
    """Allow transient GitHub API failures on reads. Retry requests themselves run once."""
    for attempt in range(3):
        try:
            return json.loads(subprocess.check_output(["gh", "api", endpoint], timeout=API_TIMEOUT_SECONDS))
        except READ_ERRORS:
            if attempt == 2:
                raise
            time.sleep(5)  # [s]


def missed_runner(repo, job):
    """Return None while runner details or the failure annotation are missing."""
    if (job["conclusion"] not in ("failure", "cancelled")
            or job.get("runner_id") or job.get("runner_name") or job.get("steps")):
        return False
    if job.get("runner_id") != 0 or job.get("steps") != []:
        return None
    annotations = get(f"{repo}/check-runs/{job['id']}/annotations?per_page=100")
    failures = {item["message"] for item in annotations if item["annotation_level"] == "failure"}
    return failures == {ACQUISITION_ERROR} if failures else None


def inspect_run(repo, run, expected_jobs):
    """Distinguish incomplete results from ongoing work and definitive outcomes."""
    complete = run["status"] == "completed"
    if complete and run.get("conclusion") is None:
        return "incomplete"
    if run["run_attempt"] >= MAX_ATTEMPTS or (complete and run["conclusion"] != "failure"):
        return "done"
    if not complete and run["status"] != "in_progress":
        return "wait"

    endpoint = f"{repo}/actions/runs/{run['id']}/attempts/{run['run_attempt']}/jobs?per_page=100"
    page = get(endpoint)
    jobs = page["jobs"]
    if len(jobs) != page["total_count"]:
        return "incomplete"
    if not complete:
        if len(jobs) >= expected_jobs and all(job.get("runner_id") and job.get("steps") for job in jobs):
            return "done"
        return "wait"

    # GitHub retries all failed jobs together, including their skipped dependents.
    # Never include a build failure, user cancellation or ambiguous failure.
    if any(not job.get("conclusion") for job in jobs):
        return "incomplete"
    failed = [job for job in jobs if job["conclusion"] not in ("success", "skipped")]
    if not failed:
        return "incomplete"
    evidence = [missed_runner(repo, job) for job in failed]
    if False in evidence:
        return "done"
    return "incomplete" if None in evidence else "retry"


def matching_runs(repo, pr, workflows):
    """Find the latest PR run for each allowed workflow on this exact head commit."""
    sha = pr["head"]["sha"]
    page = get(f"{repo}/actions/runs?event=pull_request&head_sha={sha}&per_page=100")
    matches = {}
    for run in page["workflow_runs"]:
        path = run["path"]
        if (path in workflows and run["event"] == "pull_request" and run["head_sha"] == sha
                and run["head_branch"] == pr["head"]["ref"]
                and (run["head_repository"] or {}).get("full_name") == pr["head"]["repo"]["full_name"]
                and any(item["number"] == pr["number"] for item in run["pull_requests"])):
            if path not in matches or run["id"] > matches[path]["id"]:
                matches[path] = run
    return matches


def pr_is_current(repo, pr):
    """Check that the PR is still open on the commit that triggered this watcher."""
    current = get(f"{repo}/pulls/{pr['number']}")
    return current["state"] == "open" and current["head"]["sha"] == pr["head"]["sha"]


def request_retry(repo, run_id, attempt):
    """Check for a manual rerun and submit at most one request for this attempt."""
    endpoint = f"{repo}/actions/runs/{run_id}"
    latest = get(endpoint)
    if (latest["run_attempt"] != attempt or latest["status"] != "completed"
            or latest["conclusion"] != "failure"):
        print(f"Run {run_id} changed while waiting. Skipping this attempt.")
        return
    print(f"Requesting attempt {attempt + 1} of {MAX_ATTEMPTS} for run {run_id}.")
    try:
        subprocess.run(["gh", "api", "--method", "POST", f"{endpoint}/rerun-failed-jobs"],
                       check=True, timeout=API_TIMEOUT_SECONDS)
    except subprocess.SubprocessError as error:
        # The server might have accepted the request before the connection failed.
        print(f"::warning::Retry request for run {run_id} failed ({error}). Checking for a new attempt.")


class WorkflowWatch:
    """Track delays and retry requests independently for each workflow."""

    def __init__(self, expected_jobs):
        self.expected_jobs = expected_jobs
        self.key = None
        self.retry_at = None
        self.requested = False
        self.unavailable_since = None

    def poll(self, repo, pr, run):
        """Check one snapshot and reconcile previous requests against the latest attempt."""
        if not run:
            return "missing"
        key = (run["id"], run["run_attempt"])
        if self.key is not None and key < self.key:
            return "stale"
        if key != self.key:
            self.key = key
            self.retry_at = None
            self.requested = False
            self.unavailable_since = None
        if self.requested:
            return "awaiting a new attempt"
        if self.retry_at is not None and time.monotonic() < self.retry_at:
            return "wait"

        decision = inspect_run(repo, run, self.expected_jobs)
        if decision != "retry":
            return decision
        if self.retry_at is None:
            self.retry_at = time.monotonic() + POLL_SECONDS * run["run_attempt"]
            return "wait"
        if not pr_is_current(repo, pr):
            return "stop"
        request_retry(repo, *key)
        self.requested = True
        # Confirmation gets its own grace period, even after a slow metadata read.
        self.unavailable_since = None
        return "awaiting a new attempt"

    def expired(self, decision):
        """Bound discovery and subsequent gaps in metadata independently."""
        if decision == "wait":
            self.unavailable_since = None
            return False
        now = time.monotonic()
        if self.unavailable_since is None:
            self.unavailable_since = now
        limit = DISCOVERY_SECONDS if self.key is None else METADATA_GRACE_SECONDS
        return now - self.unavailable_since >= limit


def watch(repo, pr):
    """Watch sibling workflows, stopping on a new commit or a closed PR."""
    # The PR workflow can initially show only the three jobs without dependencies.
    # Wait for the Linux, Windows and two macOS builds before exiting early.
    pending = {PR_WORKFLOW: WorkflowWatch(7)}
    if pr["base"]["ref"] == "develop":
        pending[CANARY_WORKFLOW] = WorkflowWatch(1)
    start = time.monotonic()

    while pending:
        elapsed = time.monotonic() - start
        if elapsed >= WATCH_SECONDS:
            print("::warning::Stopped watching after three hours.")
            return
        try:
            if not pr_is_current(repo, pr):
                print("The PR is closed or has a new head. Stopping.")
                return
            runs = matching_runs(repo, pr, pending)
        except READ_ERRORS as error:
            print(f"::warning::Cannot verify the PR and workflow runs ({error}).")
            runs = {}
        for path, workflow in list(pending.items()):
            try:
                decision = workflow.poll(repo, pr, runs.get(path))
            except READ_ERRORS as error:
                print(f"::warning::Cannot read {path} ({error}).")
                decision = "unavailable"
            print(f"{path} {workflow.key}: {decision}")
            if decision == "stop":
                print("The PR is closed or has a new head. Stopping.")
                return
            if decision == "done":
                del pending[path]
            elif workflow.expired(decision):
                print(f"::warning::Stopped watching {path} after repeated polls ({decision}).")
                del pending[path]
        if pending:
            time.sleep(POLL_SECONDS)


if __name__ == "__main__":
    event = json.loads(Path(os.environ["GITHUB_EVENT_PATH"]).read_text(encoding="utf-8"))
    watch(f"repos/{os.environ['GITHUB_REPOSITORY']}", event["pull_request"])
