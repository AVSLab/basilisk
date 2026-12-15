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

"""Check hosted runner retries without sending requests to GitHub."""

import importlib.util
from pathlib import Path
import subprocess
from unittest.mock import Mock

import pytest


SCRIPT = Path(__file__).resolve().parents[1] / "retry_runner_acquisition.py"
SPEC = importlib.util.spec_from_file_location("retry_runner_acquisition", SCRIPT)
retry = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(retry)

REPO = "repos/owner/repo"
PR = {
    "number": 17, "state": "open", "base": {"ref": "develop"},
    "head": {"sha": "abc", "ref": "feature", "repo": {"full_name": "owner/repo"}},
}
RUN = {
    "id": 99, "path": retry.PR_WORKFLOW, "run_attempt": 1,
    "event": "pull_request", "head_sha": "abc", "head_branch": "feature",
    "head_repository": {"full_name": "owner/repo"}, "pull_requests": [{"number": 17}],
    "status": "completed", "conclusion": "failure",
}
MISSED = {"id": 42, "conclusion": "cancelled", "runner_id": 0, "runner_name": "", "steps": []}
STARTED = {"id": 43, "conclusion": "success", "runner_id": 123, "steps": [{"name": "Checkout"}]}
ERROR = {"annotation_level": "failure",
         "message": "The job was not acquired by Runner of type hosted even after multiple attempts"}


def jobs(*items):
    """Return one page of workflow jobs."""
    return {"jobs": items, "total_count": len(items)}


@pytest.mark.parametrize("change", [
    {"conclusion": "success"}, {"runner_id": 1}, {"runner_id": None},
    {"runner_name": "runner"}, {"steps": [{"name": "Set up job"}]}, {"steps": None},
])
def test_require_unassigned_job(monkeypatch, change):
    """Reject jobs with runner activity or incomplete metadata before reading annotations."""
    get = Mock()
    monkeypatch.setattr(retry, "get", get)
    assert not retry.missed_runner(REPO, {**MISSED, **change})
    get.assert_not_called()


@pytest.mark.parametrize("annotations", [
    [{"annotation_level": "notice", "message": "Due to capacity constraints, jobs may queue."}],
    [{"annotation_level": "failure", "message": "The run was canceled by a user."}],
    [{**ERROR, "annotation_level": "warning"}],
    [ERROR, {"annotation_level": "failure", "message": "The run was canceled by a user."}],
])
def test_require_acquisition_error(monkeypatch, annotations):
    """Require the acquisition error to be the only failure reported for a job."""
    monkeypatch.setattr(retry, "get", lambda url: annotations)
    assert not retry.missed_runner(REPO, MISSED)


@pytest.mark.parametrize("page, expected", [
    (jobs({**STARTED, "conclusion": "failure"}, MISSED), "done"),
    (jobs(MISSED, {**STARTED, "conclusion": "cancelled"}), "done"),
    (jobs(STARTED), "incomplete"),
    (jobs(), "incomplete"),
    ({"jobs": [MISSED], "total_count": 101}, "incomplete"),
])
def test_no_retry_for_mixed_or_incomplete_results(monkeypatch, page, expected):
    """Preserve actual failures and allow partial listings time to settle."""
    monkeypatch.setattr(retry, "get", lambda url: page if "/jobs?" in url else [ERROR])
    assert retry.inspect_run(REPO, RUN, 7) == expected


@pytest.mark.parametrize("change", [
    {"conclusion": "cancelled"}, {"conclusion": "success"}, {"run_attempt": 3},
])
def test_terminal_runs(monkeypatch, change):
    """A stopped run, a success or the last attempt needs no further API calls."""
    get = Mock()
    monkeypatch.setattr(retry, "get", get)
    assert retry.inspect_run(REPO, {**RUN, **change}, 7) == "done"
    get.assert_not_called()


def test_workflow_selection(monkeypatch):
    """Only the latest matching PR run for this repository, commit and workflow is eligible."""
    unrelated = [
        {"event": "push"}, {"head_sha": "old"}, {"head_branch": "other"},
        {"head_repository": {"full_name": "fork/repo"}}, {"pull_requests": [{"number": 8}]},
        {"path": ".github/workflows/publish-wheels.yml"},
    ]
    runs = [{**RUN, "id": 100, **change} for change in unrelated]
    runs.extend([RUN, {**RUN, "id": 98}])
    monkeypatch.setattr(retry, "get", lambda url: {"workflow_runs": runs})
    assert retry.matching_runs(REPO, PR, {retry.PR_WORKFLOW}) == {retry.PR_WORKFLOW: RUN}


def test_exit_after_dependent_jobs_start(monkeypatch):
    """Do not leave while the build matrix is waiting for pre-commit and formatting."""
    run = {**RUN, "status": "in_progress", "conclusion": None}
    pages = [jobs(*([STARTED] * 3)), jobs(*([STARTED] * 6), MISSED), jobs(*([STARTED] * 7))]
    monkeypatch.setattr(retry, "get", Mock(side_effect=pages))
    assert retry.inspect_run(REPO, run, 7) == "wait"
    assert retry.inspect_run(REPO, run, 7) == "wait"
    assert retry.inspect_run(REPO, run, 7) == "done"


@pytest.fixture
def clock(monkeypatch):
    """Advance a local clock in place of sleeping on a runner."""
    timer = Mock()
    timer.monotonic.return_value = 0

    def advance(seconds):
        timer.monotonic.return_value += seconds
        assert timer.monotonic.return_value <= 600  # [s]

    timer.sleep.side_effect = advance
    monkeypatch.setattr(retry, "time", timer)
    return timer


def test_retry_attempts(monkeypatch, clock):
    """Batch two missed jobs, tolerate stale API responses and enforce both delays."""
    attempts = iter([1, 1, 1, 2, 2, 2, 3])
    sent = []
    canary = {**RUN, "id": 98, "path": retry.CANARY_WORKFLOW, "conclusion": "success"}

    def read(endpoint):
        if "/actions/runs?" in endpoint:
            return {"workflow_runs": [canary, {**RUN, "run_attempt": next(attempts)}]}
        if "/jobs?" in endpoint:
            assert f"/attempts/{len(sent) + 1}/" in endpoint
            return jobs(MISSED, {**MISSED, "id": 44, "conclusion": "failure"}, STARTED,
                        {"conclusion": "skipped"})
        if "/annotations?" in endpoint:
            return [ERROR]
        if endpoint == f"{REPO}/pulls/17":
            return PR
        assert endpoint == f"{REPO}/actions/runs/99"
        return {**RUN, "run_attempt": len(sent) + 1}

    def post(command, check, timeout):
        assert timeout == retry.API_TIMEOUT_SECONDS
        assert check and command == ["gh", "api", "--method", "POST",
                                     f"{REPO}/actions/runs/99/rerun-failed-jobs"]
        sent.append(clock.monotonic())

    monkeypatch.setattr(retry, "get", read)
    monkeypatch.setattr(retry.subprocess, "run", post)
    retry.watch(REPO, PR)
    assert sent == [60, 300]  # [s] Includes one stale poll and one poll to discover attempt two.


def test_retry_canary_independently(monkeypatch, clock):
    """A missed Canary runner can be retried even if the PR build had a real failure."""
    canary = {**RUN, "id": 98, "path": retry.CANARY_WORKFLOW}

    def read(endpoint):
        if "/actions/runs?" in endpoint:
            return {"workflow_runs": [RUN, canary]}
        if "/99/attempts/" in endpoint:
            return jobs({**STARTED, "conclusion": "failure"})
        if "/98/attempts/" in endpoint:
            return jobs(MISSED)
        if "/annotations?" in endpoint:
            return [ERROR, {"annotation_level": "notice", "message": "Capacity constraints"}]
        assert endpoint == f"{REPO}/pulls/17"
        return PR

    post = Mock(side_effect=lambda *args: canary.update(run_attempt=2, conclusion="success"))
    monkeypatch.setattr(retry, "get", read)
    monkeypatch.setattr(retry, "request_retry", post)
    retry.watch(REPO, PR)
    post.assert_called_once_with(REPO, 98, 1)


@pytest.mark.parametrize("change", [{"state": "closed"}, {"head": {"sha": "new"}}])
def test_changed_pr(monkeypatch, clock, change):
    """Check the PR again if it changes between polling and requesting a retry."""
    monkeypatch.setattr(retry, "matching_runs", lambda *args: {retry.PR_WORKFLOW: RUN})
    monkeypatch.setattr(retry, "inspect_run", lambda *args: "retry")
    get = Mock(side_effect=[PR, PR, {**PR, **change}])
    monkeypatch.setattr(retry, "get", get)
    post = Mock()
    monkeypatch.setattr(retry.subprocess, "run", post)
    retry.watch(REPO, {**PR, "base": {"ref": "master"}})
    assert get.call_count == 3
    post.assert_not_called()


def test_manual_rerun(monkeypatch):
    """Respect an attempt already started by another actor."""
    monkeypatch.setattr(retry, "get", lambda url: {**RUN, "run_attempt": 2})
    post = Mock()
    monkeypatch.setattr(retry.subprocess, "run", post)
    retry.request_retry(REPO, 99, 1)
    post.assert_not_called()


@pytest.fixture
def github(monkeypatch):
    """Simulate a PR failure and a successful Canary run with independent API responses."""
    api = Mock()
    api.pr.return_value = PR
    canary = {**RUN, "id": 98, "path": retry.CANARY_WORKFLOW, "conclusion": "success"}
    api.runs.return_value = [RUN.copy(), canary]
    api.jobs.return_value = jobs(MISSED)
    api.annotations.return_value = [ERROR]

    def read(endpoint):
        if endpoint == f"{REPO}/pulls/17":
            return api.pr()
        if "/actions/runs?" in endpoint:
            return {"workflow_runs": api.runs()}
        if "/annotations?" in endpoint:
            return api.annotations()
        if "/attempts/" in endpoint:
            return api.jobs(int(endpoint.split("/attempts/")[0].split("/")[-1]))
        return next(run for run in api.runs.return_value if endpoint == f"{REPO}/actions/runs/{run['id']}")

    monkeypatch.setattr(retry, "get", read)
    monkeypatch.setattr(retry.subprocess, "run", api.post)
    return api


@pytest.mark.parametrize("error", ["read", "rejected", "timeout"])
def test_workflow_api_error_isolation(github, clock, error):
    """Continue with Canary after PR API errors and never repeat an ambiguous POST."""
    build, canary = github.runs.return_value
    canary["conclusion"] = "failure"

    def list_jobs(run_id):
        if run_id == build["id"] and error == "read":
            raise subprocess.CalledProcessError(1, "gh api")
        return jobs(MISSED)

    def submit(command, **kwargs):
        if command[-1].endswith("/99/rerun-failed-jobs"):
            if error == "timeout":
                # The server accepted the request but its response was lost.
                build.update(run_attempt=2, conclusion="success")
                raise subprocess.TimeoutExpired(command, retry.API_TIMEOUT_SECONDS)
            raise subprocess.CalledProcessError(1, command)
        assert command[-1].endswith("/98/rerun-failed-jobs")
        canary.update(run_attempt=2, conclusion="success")

    github.jobs.side_effect = list_jobs
    github.post.side_effect = submit
    retry.watch(REPO, PR)
    assert canary["run_attempt"] == 2
    assert github.post.call_count == (1 if error == "read" else 2)
    if error == "timeout":
        assert clock.monotonic() == 2 * retry.POLL_SECONDS


@pytest.mark.parametrize("gap", [
    "annotations", "notice", "conclusion", "runner_id", "steps", "partial", "read", "pr",
])
def test_transient_metadata_recovers(github, clock, gap):
    """Retry once after positive evidence arrives, allowing a fresh delay for the retry."""
    build, _ = github.runs.return_value
    if gap == "annotations":
        github.annotations.side_effect = [[], [ERROR], [ERROR]]
    elif gap == "notice":
        notice = {"annotation_level": "notice", "message": "Capacity constraints"}
        github.annotations.side_effect = [[notice], [notice, ERROR], [notice, ERROR]]
    elif gap in ("conclusion", "runner_id", "steps"):
        github.jobs.side_effect = [jobs({**MISSED, gap: None}), jobs(MISSED), jobs(MISSED)]
    elif gap == "partial":
        github.jobs.side_effect = [{"jobs": [], "total_count": 1}, jobs(MISSED), jobs(MISSED)]
    elif gap == "read":
        github.jobs.side_effect = [subprocess.CalledProcessError(1, "gh api"), jobs(MISSED), jobs(MISSED)]
    else:
        github.pr.side_effect = [subprocess.CalledProcessError(1, "gh api"), PR, PR, PR, PR]

    def submit(*args, **kwargs):
        assert clock.monotonic() == 2 * retry.POLL_SECONDS
        build.update(run_attempt=2, conclusion="success")

    github.post.side_effect = submit
    retry.watch(REPO, PR)
    github.post.assert_called_once()


def test_real_failure_appears_during_delay(github, clock):
    """Recheck all job outcomes after the delay even if the earlier snapshot allowed a retry."""
    github.jobs.side_effect = [
        jobs(MISSED),
        jobs(MISSED, {**STARTED, "conclusion": None}),
        jobs(MISSED, {**STARTED, "conclusion": "failure"}),
    ]
    retry.watch(REPO, PR)
    assert clock.monotonic() == 2 * retry.POLL_SECONDS
    github.post.assert_not_called()


def test_missing_after_discovery(github, clock):
    """A single missing listing after discovery must not retire a queued workflow."""
    build, canary = github.runs.return_value
    queued = {**RUN, "status": "queued", "conclusion": None}

    def list_runs():
        if clock.monotonic() < retry.DISCOVERY_SECONDS:
            return [queued, canary]
        if clock.monotonic() == retry.DISCOVERY_SECONDS:
            return [canary]
        return [build, canary]

    github.runs.side_effect = list_runs
    github.post.side_effect = lambda *args, **kwargs: build.update(run_attempt=2, conclusion="success")
    retry.watch(REPO, PR)
    github.post.assert_called_once()


def test_delayed_retry_confirmation(github, clock):
    """Allow a full confirmation window after a gap during the retry delay."""
    build, canary = github.runs.return_value
    confirmed_at = retry.METADATA_GRACE_SECONDS + 3 * retry.POLL_SECONDS

    def list_runs():
        if clock.monotonic() >= confirmed_at:
            return [{**build, "run_attempt": 2, "conclusion": "success"}, canary]
        return [build, canary]

    def annotations():
        if 0 < clock.monotonic() < retry.POLL_SECONDS + retry.METADATA_GRACE_SECONDS:
            return []
        return [ERROR]

    github.runs.side_effect = list_runs
    github.annotations.side_effect = annotations
    retry.watch(REPO, PR)
    github.post.assert_called_once()
    assert clock.monotonic() == confirmed_at


def test_no_failure_annotation_expires(github, clock):
    """Stop waiting for a missing failure annotation without authorizing a retry."""
    github.annotations.return_value = []
    retry.watch(REPO, PR)
    assert clock.monotonic() == retry.METADATA_GRACE_SECONDS
    github.post.assert_not_called()


@pytest.mark.parametrize("change", [{"state": "closed"}, {"head": {"sha": "new"}}])
def test_stop_while_queued(github, clock, change):
    """Stop at the next poll even when no retry decision has been reached."""
    github.runs.return_value[0].update(status="queued", conclusion=None)
    github.pr.side_effect = [PR, {**PR, **change}]
    retry.watch(REPO, PR)
    assert clock.monotonic() == retry.POLL_SECONDS
    github.runs.assert_called_once()
    github.post.assert_not_called()
