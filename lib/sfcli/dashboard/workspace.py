"""
Sources under test: what changed, what was tested, and a separate copy for fixes
試験するソース: 何が変わったか、何を試験したか、直しを試すための別の作業ツリー
"""

import hashlib
import json
import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path
from typing import List, Optional, Tuple

SOURCE_SUFFIXES = {".c", ".cc", ".cpp", ".h", ".hpp", ".txt", ".cmake", ".xml", ".yaml", ".scn"}
SHARED_DIR = "firmware/common"     # the protocol headers the vehicle is built with / 機体のビルドに使う通信の定義
VEHICLE_DIRS = ("firmware/vehicle/main", "firmware/vehicle/tasks", "firmware/vehicle/components")
# A fix may touch C and C++ only: build scripts can run any command on the PC
# 直しで変えてよいのは C と C++ だけ。ビルドの定義は PC で任意のコマンドを動かせる
FIX_SUFFIXES = (".c", ".cc", ".cpp", ".h", ".hpp")
SIM_DIRS = ("simulator/sils",)
SIM_SKIP = {"build", "build-mingw", "_deps", "viz", "gui", "tests", "scenarios", "docs", "__pycache__"}
DIFF_MAX_CHARS = 200_000


def is_valid_target(target: str, root: Path) -> bool:
    return target in targets(root)


def targets(root: Path) -> List[str]:
    """`vehicle` and the user's own embedded apps / `vehicle` と自作の組み込み型 app"""
    apps = sorted(p.parent.name for p in (root / "firmware/apps").glob("*/app.yaml")
                  if "type: embedded" in p.read_text(encoding="utf-8", errors="replace"))
    return ["vehicle"] + [f"apps/{a}" for a in apps]


def fixable_dirs(target: str) -> Tuple[str, ...]:
    """Where a fix may change code: the app itself, or the vehicle firmware
    直しで変えてよい場所: 自作の app か、機体のファームウェア"""
    return (f"firmware/{target}",) if target.startswith("apps/") else VEHICLE_DIRS


def may_change(name: str, target: str) -> bool:
    """Whether a fix may touch this file (a path inside the repository)
    直しで変えてよいファイルか（リポジトリの中のパス）"""
    return name.startswith(tuple(d + "/" for d in fixable_dirs(target))) and name.endswith(FIX_SUFFIXES)


def is_ignored(tree: Path, path: Path) -> bool:
    return subprocess.run(["git", "check-ignore", "-q", "--", str(path)], cwd=tree, capture_output=True).returncode == 0


def _source_files(root: Path, target: str):
    dirs = list(VEHICLE_DIRS) + [SHARED_DIR] + list(SIM_DIRS) + ([f"firmware/{target}"] if target != "vehicle" else [])
    for d in dirs:
        for here, folders, files in os.walk(root / d):
            # Build output holds tens of thousands of files: do not even enter it
            # ビルド出力には数万のファイルがあるので、中に入らない
            skip = SIM_SKIP if d in SIM_DIRS and Path(here) == root / d else {"build"}
            folders[:] = sorted(f for f in folders if f not in skip)
            for name in sorted(files):
                if os.path.splitext(name)[1] in SOURCE_SUFFIXES or name.startswith("Kconfig") or name == "idf_component.yml":
                    yield Path(here, name)
    yield from (root / f for f in VEHICLE_SETTINGS if (root / f).is_file())


# Not C, but it changes what is built for the vehicle / C ではないが、機体用にビルドされるものを変える
VEHICLE_SETTINGS = ("firmware/vehicle/CMakeLists.txt", "firmware/vehicle/sdkconfig.defaults", "firmware/vehicle/partitions.csv")


def local_config(root: Path) -> str:
    """Names the local `sdkconfig`, which menuconfig edits and a build may complete.
    It is not part of the fingerprint, since the SILS does not use it.
    手元の `sdkconfig` に名前を付ける。menuconfig が編集し、ビルドが書き足すことがある。SILS は
    使わないので、ソースの版には含めない。"""
    try:
        return hashlib.sha256((root / "firmware/vehicle/sdkconfig").read_bytes().replace(b"\r\n", b"\n")).hexdigest()[:10]
    except OSError:
        return ""


def stamp(root: Path, target: str) -> int:
    """Cheap value that changes when a source file or the commit does (times and
    sizes only)
    ソースかコミットが変わると変わる軽い値（更新時刻と大きさだけを見る）"""
    try:
        head = git(root, "rev-parse", "HEAD")
    except (GitError, OSError):
        head = b""
    return hash((head, local_config(root)) + tuple((str(p), s.st_mtime_ns, s.st_size) for p in _source_files(root, target) for s in [p.stat()]))


def fingerprint(root: Path, target: str) -> str:
    """Names a version of the sources by content; equal text gives an equal name
    内容でソースの版に名前を付ける。中身が同じなら同じ名前になる"""
    h = hashlib.sha256(target.encode())
    for p in _source_files(root, target):
        h.update(p.relative_to(root).as_posix().encode() + b"\0")
        h.update(p.read_bytes().replace(b"\r\n", b"\n") + b"\0")
    return h.hexdigest()[:10]


def experiment_key(exp: dict, noise: str) -> str:
    """Names what was asked of the flight / 何を試したかに名前を付ける"""
    def same(x):        # a browser sends 1.0 as 1 / ブラウザは 1.0 を 1 として送る
        if isinstance(x, dict):
            return {k: same(v) for k, v in x.items()}
        return [same(v) for v in x] if isinstance(x, list) else float(x) if isinstance(x, int) and not isinstance(x, bool) else x
    text = json.dumps(same([exp["steps"], exp["criteria"], noise]), sort_keys=True, ensure_ascii=False)
    return hashlib.sha256(text.encode()).hexdigest()[:10]


# --- git --------------------------------------------------------------------------

class GitError(RuntimeError):
    pass


def git(root: Path, *args: str, data: Optional[bytes] = None, env: Optional[dict] = None) -> bytes:
    # quotepath=off keeps Japanese file names readable / 日本語のファイル名をそのまま出す
    r = subprocess.run(["git", "-c", "core.quotepath=off", *args], cwd=root, input=data, capture_output=True,
                       env={**os.environ, **env} if env else None)
    if r.returncode != 0:
        raise GitError(r.stderr.decode("utf-8", "replace").strip() or f"git {args[0]} failed")
    return r.stdout


# The user's git settings (colour, no a/ b/ prefix, external tools) must not change a patch
# 利用者の git の設定（色、a/ b/ の有無、外部ツール）で差分の形が変わらないようにする
_DIFF = ("diff", "--no-color", "--no-ext-diff", "--no-textconv", "--src-prefix=a/", "--dst-prefix=b/")


def _paths(target: str) -> List[str]:
    return ["firmware/vehicle", SHARED_DIR, "simulator/sils"] + ([f"firmware/{target}"] if target != "vehicle" else [])


def _untracked(root: Path, paths: List[str]) -> List[str]:
    return [f for f in git(root, "ls-files", "-o", "--exclude-standard", "-z", "--", *paths).decode("utf-8", "replace").split("\0") if f]


def changes(root: Path, target: str) -> dict:
    """Uncommitted changes of the sources under test
    試験するソースの、コミットしていない変更"""
    try:
        existing = [p for p in _paths(target) if (root / p).exists()]
        diff = git(root, *_DIFF, "HEAD", "--", *existing).decode("utf-8", "replace")
        files = []
        for line in git(root, "diff", "HEAD", "--numstat", "-z", "--no-renames", "--", *existing).decode("utf-8", "replace").split("\0"):
            if line.count("\t") == 2:
                added, removed, name = line.split("\t")
                files.append({"name": name, "added": added, "removed": removed})
        files += [{"name": f, "added": "new", "removed": "0"} for f in _untracked(root, existing)]
        head = git(root, "log", "-1", "--format=%h %s").decode("utf-8", "replace").strip()
        return {"files": files, "diff": diff[:DIFF_MAX_CHARS], "head": head}
    except (GitError, OSError) as e:
        return {"files": [], "diff": "", "head": "", "error": str(e)}


def snapshot(root: Path, target: str) -> str:
    """Record the sources under test as a git tree, without touching the user's
    index or branch, so that two runs can be compared later. "" without git.
    試験するソースを git のツリーとして記録する。利用者のインデックスにもブランチにも
    触れない。後で 2 回の実行を比べるために使う。git が使えなければ ""。"""
    try:
        with tempfile.TemporaryDirectory() as d:
            env = {"GIT_INDEX_FILE": str(Path(d) / "index")}
            git(root, "read-tree", "HEAD", env=env)
            git(root, "add", "-A", "--", *[p for p in _paths(target) if (root / p).exists()], env=env)
            return git(root, "write-tree", env=env).decode().strip()
    except (GitError, OSError):
        return ""


def diff_snapshots(root: Path, before: str, after: str) -> str:
    try:
        return git(root, *_DIFF, before, after).decode("utf-8", "replace")[:DIFF_MAX_CHARS]
    except (GitError, OSError):
        return ""       # git has pruned an old tree / 古いツリーは git が片付けることがある


# --- A separate copy of the repository for fixes / 直しを試すための別の作業ツリー ---

def fix_tree_path(root: Path) -> Path:
    """Beside the clone, as CLAUDE.md asks of every worktree
    CLAUDE.md の決まりどおり、クローンの隣の .wt/ に置く"""
    base = root.parent if root.parent.name.endswith(".wt") else root.parent / f"{root.name}.wt"
    return base / "dashboard-fix"


class _Lock:
    """Held by one process while it uses the fix tree: the clone and all its
    worktrees share that tree. The OS drops it when the process ends.
    直し用の作業ツリーを使う間、1 つのプロセスだけが持つ。クローンとその作業ツリーは
    すべて同じ直し用の作業ツリーを使うため。プロセスが終われば OS が外す。"""

    def __init__(self, path: Path):
        self._file = open(path, "a+")
        try:
            if sys.platform == "win32":
                import msvcrt
                self._file.seek(0)
                msvcrt.locking(self._file.fileno(), msvcrt.LK_NBLCK, 1)
            else:
                import fcntl
                fcntl.flock(self._file, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError:
            self._file.close()
            raise GitError("別のダッシュボードが直しを試しています / another dashboard is working on a fix")

    def release(self) -> None:
        self._file.close()


def _git_path(tree: Path, which: str) -> Path:
    return Path(git(tree, "rev-parse", "--path-format=absolute", which).decode("utf-8", "replace").strip())


def lock_fix_tree(root: Path) -> _Lock:
    return _Lock(_git_path(root, "--git-common-dir") / "sf-dashboard.lock")


_WORKING = "working"


def _marker(tree: Path) -> Path:
    """Kept in git's own folder for this worktree, so it is never part of a fix
    この作業ツリーの git の管理フォルダに置くので、直しには混ざらない"""
    return _git_path(tree, "--git-dir") / "sf-dashboard"


def _content(tree: Path) -> str:
    git(tree, "add", "-A")
    return git(tree, "write-tree").decode().strip()


def leave_fix_tree(tree: Path) -> None:
    """Note how the dashboard left the tree, to notice edits made there by hand
    ダッシュボードが手を離したときの中身を控える。後で、人が編集したかが分かる"""
    _marker(tree).write_text(_content(tree), encoding="utf-8")


def prepare_fix_tree(root: Path) -> Path:
    """Make the fix tree equal to the sources now on the user's disk, and
    commit that state there (on no branch) so that a fix shows as a diff.
    The build folder is kept, so later builds take seconds.

    直し用の作業ツリーを、利用者の手元の今のソースと同じにし、その状態をそこで
    コミットする（どのブランチにも載せない）。直しは差分として取り出せる。
    ビルドフォルダは残すので、2 回目からのビルドは数秒で済む。"""
    tree = fix_tree_path(root)
    head = git(root, "rev-parse", "HEAD").decode().strip()
    if tree.resolve() == root.resolve():
        raise GitError(f"ここは直し用の作業ツリーです。元のクローンで sf dashboard を動かしてください / this is the fix tree itself: {tree}")
    if tree.exists():
        # Never reset a folder this function did not make, nor one edited by hand since
        # この関数が作ったものでないフォルダと、その後に人が編集したフォルダは、決して元に戻さない
        ours = git(root, "rev-parse", "--path-format=absolute", "--git-common-dir").decode().strip()
        theirs = git(tree, "rev-parse", "--path-format=absolute", "--git-common-dir").decode().strip()
        top = Path(git(tree, "rev-parse", "--show-toplevel").decode().strip())
        if ours != theirs or top.resolve() != tree.resolve():
            raise GitError(f"{tree} is not a worktree of this repository")
        marker = _marker(tree)
        left = marker.read_text(encoding="utf-8") if marker.exists() else ""
        if git(tree, "branch", "--show-current").strip() or left not in (_WORKING, _content(tree)):
            raise GitError(f"{tree} に、ダッシュボードが行ったのではない変更があります。要る分を別の所に移し、"
                           f"git worktree remove --force で消してからやり直してください / it holds changes the dashboard did not make")
        git(tree, "reset", "-q", "--hard")
        git(tree, "clean", "-fdq")
        git(tree, "checkout", "-q", "--detach", head)
    else:
        # --force: git may still list a tree of this name whose folder was deleted.
        # No `worktree prune`: it would also forget other trees that are only unplugged.
        # --force: フォルダだけ消された同名の作業ツリーが、git の一覧に残っていることがある。
        # `worktree prune` は使わない。外したドライブにあるほかの作業ツリーまで忘れてしまう
        git(root, "worktree", "add", "-q", "--force", "--detach", str(tree), head)
    _marker(tree).write_text(_WORKING, encoding="utf-8")

    scope = [p for p in ("firmware", "simulator", "lib", "analysis/experiments") if (root / p).exists()]
    patch = git(root, *_DIFF, "--binary", "HEAD", "--", *scope)
    if patch:
        git(tree, "apply", "--whitespace=nowarn", "-", data=patch)
    for name in _untracked(root, scope):
        if name.endswith("/"):
            raise GitError(f"中に別の git リポジトリがあるので、写しを作れません / a git repository inside this one: {name}")
        (tree / name).parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(root / name, tree / name)
    git(tree, "add", "-A")
    git(tree, "-c", "user.name=sf dashboard", "-c", "user.email=dashboard@localhost", "-c", "commit.gpgsign=false",
        "commit", "-q", "--no-verify", "--allow-empty", "-m", "state of the sources before the fix")
    return tree


def fix_patch(tree: Path, target: str) -> Tuple[bytes, List[str]]:
    """The fix as a patch, and the changed files that a fix may not touch
    直しの差分と、直しで変えてはいけないのに変わったファイル"""
    git(tree, "add", "-A")
    # Each change comes as ":oldmode newmode ..." and a name. A link is never a source file
    # 変更は 1 つずつ「:前の種類 後の種類 ...」と名前で出る。リンクはソースファイルとみなさない
    words = git(tree, "diff", "--cached", "--raw", "--no-renames", "-z").decode("utf-8", "replace").split("\0")
    names = [(name, head.split()[1] in ("100644", "100755", "000000")) for head, name in zip(words[::2], words[1::2])]
    return git(tree, *_DIFF, "--cached", "--binary"), [n for n, plain in names if not (plain and may_change(n, target))]


def apply_patch(root: Path, patch: bytes) -> None:
    """Put the fix into the user's files. All or nothing: git checks the whole
    patch first, so edits made meanwhile are never overwritten.
    直しを利用者のファイルに入れる。git が先に全体を確かめるので、途中まで入ることは
    なく、その間にした編集を上書きすることもない。"""
    git(root, "apply", "--check", "--whitespace=nowarn", "-", data=patch)
    git(root, "apply", "--whitespace=nowarn", "-", data=patch)
