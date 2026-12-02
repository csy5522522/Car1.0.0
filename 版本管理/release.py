"""从 Git 提交标记、导出功能板和 MaixCAM 的独立发行版。"""
import argparse
import hashlib
from pathlib import Path
import re
import subprocess
import sys
import tempfile


ROOT = Path(__file__).resolve().parents[1]
COMPONENTS = {"firmware": "功能板", "maixcam": "MaixCAM"}


def git(*args):
    return subprocess.run(
        ["git", "--literal-pathspecs", *args], cwd=ROOT, stdout=subprocess.PIPE, check=True
    ).stdout


def release_files(commit, folder, version):
    manifest = f"版本管理/{folder}/files.txt"
    entries = git("show", f"{commit}:{manifest}").decode("utf-8-sig").splitlines()
    paths = [p for p in entries if p.strip() and not p.startswith("#")]
    paths.extend([manifest, f"版本管理/{folder}/{version}.md"])
    tree = git("ls-tree", "-rz", "--full-tree", commit)
    regular = set()
    for entry in tree.split(b"\0"):
        if entry:
            meta, name = entry.split(b"\t", 1)
            if meta.split()[0] in (b"100644", b"100755"):
                regular.add(name.decode("utf-8"))
    if len(paths) != len(set(paths)):
        raise ValueError("发布清单有重复路径")
    missing = sorted(set(paths) - regular)
    if missing:
        raise ValueError("提交中缺少发布文件：" + "、".join(missing))
    return paths


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=("publish", "export"))
    parser.add_argument("component", choices=COMPONENTS)
    parser.add_argument("version", help="例如 v1.0.1")
    parser.add_argument("--out", type=Path, default=ROOT / "output" / "版本发布",
                        help="发布包的保存目录")
    args = parser.parse_args()
    if not re.fullmatch(r"v(?:0|[1-9][0-9]*)\.(?:0|[1-9][0-9]*)\.(?:0|[1-9][0-9]*)", args.version):
        parser.error("版本号应采用 v主版本.次版本.修订版本 的格式")
    publish = args.action == "publish"
    tag = f"{args.component}/{args.version}"
    ref = "HEAD" if publish else f"refs/tags/{tag}"
    commit = git("rev-parse", "--verify", ref + "^{commit}").decode("ascii").strip()
    paths = release_files(commit, COMPONENTS[args.component], args.version)
    if publish and git("status", "--porcelain=v1", "-z", "--", *paths):
        raise ValueError("发布文件有未提交变更。请先检查并提交，再标记此版本。")

    args.out.mkdir(parents=True, exist_ok=True)
    destination = args.out / f"{args.component}-{args.version}.zip"
    with tempfile.TemporaryDirectory(dir=args.out) as staging:
        archive = Path(staging) / "release.zip"
        git("archive", "--format=zip", "-o", str(archive.resolve()), commit, "--", *paths)
        digest = hashlib.sha256(archive.read_bytes()).hexdigest()
        if destination.exists() and hashlib.sha256(destination.read_bytes()).hexdigest() != digest:
            raise ValueError(f"目标位置已有内容不同的文件：{destination}。可用 --out 导出到其他目录。")
        if publish:
            # Pin the exact commit used for the archive. Git refuses an existing tag.
            git("tag", "-a", tag, commit, "-m", f"{COMPONENTS[args.component]} {args.version}")
        archive.replace(destination)
    print(f"{tag}  {commit}\nSHA-256  {digest}\n{destination.resolve()}")


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, subprocess.CalledProcessError) as error:
        sys.exit(str(error))
