"""
sf dashboard: experiment limits, the verdict, the fix loop and who may use the API
sf dashboard の試験: 実験の上限、合否の判定、直しの流れ、API を使える相手

Nothing here builds the firmware or calls Claude Code: both are replaced.
ファームウェアのビルドと Claude Code は、どちらも代役に置き換える。
"""

import copy
import http.client
import json
import math
import subprocess
import sys
import threading
import time
from types import SimpleNamespace

import pytest

from sfcli.dashboard import engine as engine_module
from sfcli.dashboard import experiment as xp
from sfcli.dashboard import fixer, server, workspace

EXP = {"name": "up_once", "title": "浮いて上がる",
       "steps": [["takeoff"], ["hold", 6], ["up", 30], ["hold", 5], ["land"]],
       "criteria": [{"label": "高さ", "signal": "height", "stat": "mean", "step": 4, "from": 0, "to": 5, "min": 0.7, "max": 0.9}]}


def _with(**kw):
    return {**copy.deepcopy(EXP), **kw}


# --- Experiment / 実験 ---

def test_sample_experiments_are_valid():
    names = {e["name"] for e in xp.load_all()}
    assert names == {p.stem for p in xp.folder().glob("*.json")} and names


@pytest.mark.parametrize("steps", [
    [["hold", 5], ["land"]],                                                # never takes off / 離陸しない
    [["takeoff"], ["hold", 5]],                                             # never lands / 着陸しない
    [["takeoff"], ["forward", 100], ["forward", 100], ["land"]],            # 2 m away / 2 m 離れる
    [["takeoff"], ["up", 100], ["land"]],                                   # above 1.2 m / 1.2 m を超える
    [["takeoff"], ["down", 40], ["land"]],                                  # below 0.2 m / 0.2 m を下回る
    [["takeoff"], ["up", 500], ["land"]],
    [["takeoff"], ["up", float("nan")], ["land"]],
    [["takeoff"], ["up", True], ["land"]],
    [["takeoff"], ['hold 1"\n+ api "emergency', 1], ["land"]],              # not a verb / 手順にない
    [["takeoff"]] + [["hold", 30]] * 5 + [["land"]],                        # too long / 長すぎる
])
def test_steps_outside_the_limits_are_refused(steps):
    with pytest.raises(xp.ExperimentError):
        xp.validate(_with(steps=steps, criteria=[{**EXP["criteria"][0], "step": 1}]))


def test_distance_counts_turns():
    # Out 1 m, turn round, back 1 m: never more than 1 m away
    # 1 m 進み、向きを変えて 1 m 戻る。離陸点から 1 m より遠くへは行かない
    xp.validate(_with(steps=[["takeoff"], ["forward", 100], ["cw", 180], ["forward", 100], ["land"]]))


@pytest.mark.parametrize("name", ["", "../x", "A", "a/b", "1a", "a" * 41])
def test_names_that_are_not_file_names_are_refused(name):
    with pytest.raises(xp.ExperimentError):
        xp.validate(_with(name=name))


def test_scenario_times_match_the_starts():
    text, seconds, starts = xp.to_scenario(EXP)
    assert 'api "takeoff"' in text and 'api "up 30"' in text and 'api "land"' in text
    assert starts == sorted(starts) and len(starts) == len(EXP["steps"]) and seconds > starts[-1]


# --- Verdict / 合否 ---

def _streams(height_truth, height_estimate=None):
    pd = pytest.importorskip("pandas")
    np = pytest.importorskip("numpy")
    t = np.arange(0, 40, 0.05)

    def frame(height):
        zero = np.zeros_like(t)
        return pd.DataFrame({"timestamp_us": t * 1e6, "pos_x": zero, "pos_y": zero, "pos_z": -np.array([height(x) for x in t]),
                             "vel_x": zero, "vel_y": zero, "vel_z": zero, "quat_x": zero, "quat_y": zero})
    estimate = frame(height_estimate or height_truth)
    return {"truth": frame(height_truth), "posvel": estimate, "attitude": estimate}


def _judge(monkeypatch, streams):
    from sfcli.dashboard import judge
    import sflog
    monkeypatch.setattr(sflog, "load", lambda bundle: SimpleNamespace(streams=streams))
    return judge.judge("x", EXP, xp.to_scenario(EXP)[2])


def _flight(top):
    start = xp.to_scenario(EXP)[2]
    return lambda t: 0.0 if t < start[0] + 1 or t > start[4] + 4 else 0.5 if t < start[2] else top


def test_verdict(monkeypatch):
    assert _judge(monkeypatch, _streams(_flight(0.8)))["ok"]
    r = _judge(monkeypatch, _streams(_flight(0.6)))
    assert not r["ok"] and [c["key"] for c in r["checks"] if not c["ok"]] == ["criterion"]


def test_a_wrong_estimate_cannot_hide_a_bad_flight(monkeypatch):
    r = _judge(monkeypatch, _streams(_flight(0.6), _flight(0.8)))
    assert r["source"] == "truth" and not r["ok"]


def test_invalid_numbers_fail_and_stay_readable(monkeypatch):
    r = _judge(monkeypatch, _streams(lambda t: math.nan if t > 20 else _flight(0.8)(t)))
    assert not r["ok"]
    json.dumps(r, allow_nan=False)      # a browser cannot read NaN / ブラウザは NaN を読めない


# --- The fix loop, on a small repository / 直しの流れ（小さなリポジトリで） ---

GAIN = "firmware/vehicle/main/gain.cpp"


def _git(root, *args):
    return subprocess.run(["git", "-c", "user.name=t", "-c", "user.email=t@localhost", *args], cwd=root,
                          check=True, capture_output=True, text=True).stdout


@pytest.fixture
def clone(tmp_path):
    root = tmp_path / "clone"
    for name, text in ((GAIN, "float kp = 0.85f;\n"), ("simulator/sils/CMakeLists.txt", "# sils\n"),
                       ("firmware/vehicle/main/CMakeLists.txt", "# main\n"), (".gitignore", "logs/\n")):
        (root / name).parent.mkdir(parents=True, exist_ok=True)
        (root / name).write_text(text, encoding="utf-8")
    _git(root, "init", "-q", "-b", "main")
    _git(root, "config", "core.autocrlf", "false")
    _git(root, "add", "-A")
    _git(root, "commit", "-q", "-m", "start")
    return root


@pytest.fixture
def engine(clone, monkeypatch):
    """An engine whose check only reads the gain from the sources under test
    試験するソースのゲインを読むだけの check に置き換えた Engine"""
    def check(root, exp, target, noise, out, runner, stage=lambda name, state: None):
        out.mkdir(parents=True)
        ok = "0.85f" in (root / GAIN).read_text(encoding="utf-8")
        result = {"ok": ok, "experiment": exp, "target": target, "noise": noise, "time": time.time(),
                  "code": workspace.fingerprint(root, target), "tree": workspace.snapshot(root, target),
                  "key": workspace.experiment_key(exp, noise), "failed_at": None if ok else "judge", "checks": [],
                  "curves": {}, "text": [], "tail": [], "source": "truth"}
        (out / "result.json").write_text(json.dumps(result), encoding="utf-8")
        return result
    monkeypatch.setattr(engine_module, "check", check)
    monkeypatch.setattr(fixer, "find_claude", lambda: "claude")
    return engine_module.Engine(clone, clone / "logs" / "dashboard")


def _claude(monkeypatch, *edits):
    """Claude Code that makes one edit a round / 1 回ごとに 1 つ編集する代役の Claude Code"""
    edits, seen = list(edits), []

    def command(claude, target, session):
        seen.append(session)
        name, text = edits.pop(0)
        done = {"type": "result", "subtype": "success", "session_id": "s1", "result": "直しました"}
        code = ("import sys, pathlib; sys.stdin.read(); "
                + (f"pathlib.Path({name!r}).write_text({text!r}, encoding='utf-8'); " if name else "")
                + f"print({json.dumps(done)!r})")
        return [sys.executable, "-c", code]
    monkeypatch.setattr(fixer, "_command", command)
    return seen


def _finish(engine):
    for _ in range(600):
        if not engine.job:
            return
        time.sleep(0.05)
    raise AssertionError("the job did not end / 処理が終わらない")


def _break_and_check(engine, clone):
    engine.start_check(EXP, "n1")
    _finish(engine)
    assert engine.history[-1]["ok"]
    (clone / GAIN).write_text("float kp = 0.02f;\n", encoding="utf-8")
    engine.refresh_code()
    engine.start_check(EXP, "n1")
    _finish(engine)
    assert not engine.history[-1]["ok"]
    return engine.history[-1]["id"]


def test_a_fix_reaches_the_user_only_when_adopted(engine, clone, monkeypatch):
    failed = _break_and_check(engine, clone)
    assert "-float kp = 0.85f;" in engine.last_pass_diff(engine.run_result(failed))
    # Wrong at first, right in the second round, in the same conversation
    # 1 回目は外れ、2 回目で直る。2 回目は同じ会話の続き
    seen = _claude(monkeypatch, (GAIN, "float kp = 0.1f;\n"), (GAIN, "float kp = 0.85f;\n"))
    engine.start_fix(failed, "")
    _finish(engine)
    assert engine.fix["state"] == "ready" and engine.fix["rounds"] == 2 and seen == [None, "s1"]
    assert "0.02f" in (clone / GAIN).read_text(encoding="utf-8")
    before = _git(clone, "log", "--format=%H", "--all")
    engine.adopt_fix()
    assert "0.85f" in (clone / GAIN).read_text(encoding="utf-8")
    assert _git(clone, "log", "--format=%H", "--all") == before     # nothing was committed to a branch / コミットはしない


def test_an_edit_made_meanwhile_is_not_overwritten(engine, clone, monkeypatch):
    failed = _break_and_check(engine, clone)
    _claude(monkeypatch, (GAIN, "float kp = 0.85f;\n"))
    engine.start_fix(failed, "")
    _finish(engine)
    (clone / GAIN).write_text("float kp = 0.5f;  // mine\n", encoding="utf-8")
    with pytest.raises(xp.ExperimentError):
        engine.adopt_fix()
    assert "mine" in (clone / GAIN).read_text(encoding="utf-8")


@pytest.mark.parametrize("edit, state", [
    (("simulator/sils/CMakeLists.txt", "x"), "outside"),
    (("firmware/vehicle/main/CMakeLists.txt", "x"), "outside"),     # build scripts run commands / ビルドの定義はコマンドを動かせる
    (("firmware/vehicle_tool.cpp", "x"), "outside"),
    ((None, None), "nothing"),
])
def test_a_fix_in_the_wrong_place_is_not_offered(engine, clone, monkeypatch, edit, state):
    failed = _break_and_check(engine, clone)
    _claude(monkeypatch, edit)
    engine.start_fix(failed, "")
    _finish(engine)
    assert engine.fix["state"] == state
    with pytest.raises(xp.ExperimentError):
        engine.adopt_fix()


def test_three_rounds_at_most(engine, clone, monkeypatch):
    failed = _break_and_check(engine, clone)
    seen = _claude(monkeypatch, *[(GAIN, f"float kp = 0.{n}f;\n") for n in (1, 2, 3, 4)])
    engine.start_fix(failed, "")
    _finish(engine)
    assert engine.fix["state"] == "failed" and len(seen) == fixer.ROUNDS


def test_a_folder_that_is_not_ours_is_left_alone(engine, clone, monkeypatch):
    tree = workspace.fix_tree_path(clone)
    tree.mkdir(parents=True)
    (tree / "notes.txt").write_text("mine", encoding="utf-8")
    failed = _break_and_check(engine, clone)
    _claude(monkeypatch, (GAIN, "float kp = 0.85f;\n"))
    engine.start_fix(failed, "")
    _finish(engine)
    assert engine.fix["state"] == "error" and (tree / "notes.txt").read_text(encoding="utf-8") == "mine"


def _ask_for_a_good_fix(engine, clone, monkeypatch):
    (clone / GAIN).write_text("float kp = 0.02f;\n", encoding="utf-8")
    engine.refresh_code()
    engine.start_check(EXP, "n1")
    _finish(engine)
    _claude(monkeypatch, (GAIN, "float kp = 0.85f;\n"))
    engine.start_fix(engine.history[-1]["id"], "")
    _finish(engine)
    return engine.fix["state"]


def test_hand_edits_in_the_fix_tree_are_not_erased(engine, clone, monkeypatch):
    assert _ask_for_a_good_fix(engine, clone, monkeypatch) == "ready"
    assert _ask_for_a_good_fix(engine, clone, monkeypatch) == "ready"       # its own changes are no obstacle / 自分の変更では止まらない
    mine = workspace.fix_tree_path(clone) / "firmware/vehicle/main/mine.cpp"
    mine.write_text("// mine\n", encoding="utf-8")
    assert _ask_for_a_good_fix(engine, clone, monkeypatch) == "error" and mine.exists()


def test_the_fix_tree_is_not_its_own_fix_tree(engine, clone, monkeypatch):
    assert _ask_for_a_good_fix(engine, clone, monkeypatch) == "ready"
    with pytest.raises(workspace.GitError):
        workspace.prepare_fix_tree(workspace.fix_tree_path(clone))


def test_a_worktree_that_is_away_is_not_forgotten(engine, clone, monkeypatch, tmp_path):
    _git(clone, "worktree", "add", "-q", "-b", "other", str(tmp_path / "usb"))
    (tmp_path / "usb").rename(tmp_path / "away")
    assert _ask_for_a_good_fix(engine, clone, monkeypatch) == "ready"
    (tmp_path / "away").rename(tmp_path / "usb")
    assert _git(tmp_path / "usb", "branch", "--show-current").strip() == "other"


def test_only_one_dashboard_uses_the_fix_tree(engine, clone, monkeypatch):
    lock = workspace.lock_fix_tree(clone)
    assert _ask_for_a_good_fix(engine, clone, monkeypatch) == "error"
    lock.release()
    assert _ask_for_a_good_fix(engine, clone, monkeypatch) == "ready"


def test_git_settings_do_not_change_the_patch(engine, clone, monkeypatch):
    for key, value in (("diff.noprefix", "true"), ("color.ui", "always"), ("diff.mnemonicPrefix", "true")):
        _git(clone, "config", key, value)
    assert _ask_for_a_good_fix(engine, clone, monkeypatch) == "ready"
    engine.adopt_fix()
    assert "0.85f" in (clone / GAIN).read_text(encoding="utf-8")


def test_a_deleted_record_and_a_commit_are_noticed(engine, clone):
    failed = _break_and_check(engine, clone)
    result = engine.run_result(failed)
    for p in engine.runs_dir.glob("*/result.json"):
        p.unlink()
    assert engine.run_result(failed) is None and engine.last_pass_diff(result) == ""
    assert engine.code["files"]
    _git(clone, "commit", "-q", "-a", "-m", "keep")
    engine.refresh_code()
    assert not engine.code["files"]


def test_build_output_does_not_name_the_code(clone):
    before = workspace.fingerprint(clone, "vehicle")
    for folder in ("build", "build-mingw"):
        p = clone / "simulator/sils" / folder / "_deps" / "x.h"
        p.parent.mkdir(parents=True)
        p.write_text("x", encoding="utf-8")
    assert workspace.fingerprint(clone, "vehicle") == before
    shared = clone / "firmware/common/protocol/include/udp_protocol.hpp"
    shared.parent.mkdir(parents=True)
    shared.write_text("x", encoding="utf-8")
    assert workspace.fingerprint(clone, "vehicle") != before


def test_code_changed_during_the_build_gets_no_verdict(clone, tmp_path):
    class Builder:
        def run(self, cmd, cwd, env=None, data=None, on_line=None):
            assert "build" in cmd
            (clone / GAIN).write_text("float kp = 0.5f;\n", encoding="utf-8")
            return 0
    with pytest.raises(xp.ExperimentError):
        engine_module.check(clone, EXP, "vehicle", "n1", tmp_path / "out", Builder())


def test_save_does_not_replace_another_experiment(tmp_path, monkeypatch):
    monkeypatch.setattr(xp, "folder", lambda root=None: tmp_path)
    xp.save(EXP)
    with pytest.raises(xp.ExperimentError):
        xp.save(_with(title="other"))
    xp.save(_with(title="other"), opened_as="up_once")
    (tmp_path / "sjis.json").write_bytes("{\"title\": \"高さ\"}".encode("shift_jis"))
    assert [e["title"] for e in xp.load_all()] == ["other"]


def test_claude_code_gets_no_tool_that_runs_commands():
    cmd = fixer._command("claude", "vehicle", None)
    assert cmd[cmd.index("--tools") + 1] == "Read,Grep,Glob,Edit"
    allowed = cmd[cmd.index("--allowedTools") + 1].split(",")
    assert [a for a in allowed if a.startswith("Edit")] == [f"Edit(/{d}/**)" for d in workspace.VEHICLE_DIRS]
    assert "--restricted" in cmd and cmd[cmd.index("--permission-mode") + 1] == "dontAsk"
    assert not any("dangerously" in c or "bypass" in c for c in cmd)


def test_stop_ends_what_the_job_started():
    lines = []
    runner = engine_module.Runner(lines.append)
    child = "import subprocess, sys; subprocess.run([sys.executable, '-c', 'import time; print(1, flush=True); time.sleep(60)'])"
    threading.Timer(1.0, runner.cancel).start()
    began = time.time()
    with pytest.raises(engine_module.Cancelled):
        runner.run([sys.executable, "-c", child], cwd=None)
    assert time.time() - began < 30


# --- Who may use the API / API を使える相手 ---

@pytest.fixture
def site(engine):
    httpd = server.Server(0, engine)
    threading.Thread(target=httpd.serve_forever, daemon=True).start()
    yield httpd
    httpd.shutdown()
    httpd.server_close()


def _ask(site, method, path, body=None, **headers):
    c = http.client.HTTPConnection("127.0.0.1", site.server_port, timeout=10)
    c.request(method, path, body, headers)
    r = c.getresponse()
    return r.status, r.read().decode("utf-8")


def test_only_this_pc_and_only_our_page(site, engine):
    assert site.server_address[0] == "127.0.0.1"
    status, page = _ask(site, "GET", "/")
    assert status == 200 and site.token in page
    # A page elsewhere that points its own name at 127.0.0.1 gets nothing, the token least of all
    # 自分の名前を 127.0.0.1 に向けたよその画面には、合い言葉も何も渡さない
    status, text = _ask(site, "GET", "/", Host="evil.example")
    assert status == 403 and site.token not in text
    assert _ask(site, "POST", "/api/check", json.dumps({"experiment": EXP}))[0] == 403
    assert _ask(site, "POST", "/api/check", json.dumps({"experiment": EXP}), **{"X-SF-Token": "x"})[0] == 403
    assert not engine.job and not engine.history
    assert _ask(site, "POST", "/api/check", "{}", **{"X-SF-Token": site.token})[0] == 400
    assert _ask(site, "POST", "/api/target", '{"target": "../x"}', **{"X-SF-Token": site.token})[0] == 400
    assert _ask(site, "GET", "/api/run?id=../../x")[0] == 404


def test_the_page_reads_nothing_from_outside():
    for p in server.ASSETS.iterdir():
        text = p.read_text(encoding="utf-8")
        assert "http://" not in text and "https://" not in text, p.name
