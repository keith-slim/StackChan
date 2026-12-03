import os
import re
import subprocess
import json


def apply_repo_patch(path, patch_path):
    # Normalize Windows patch checkouts in memory; Git still handles the
    # dependency's own checkout line-ending rules.
    with open(patch_path, "rb") as patch_file:
        patch_data = patch_file.read().replace(b"\r\n", b"\n")

    command = ["git", "-C", path, "apply"]
    check_result = subprocess.run(
        command + ["--check", "-"], input=patch_data, capture_output=True
    )
    if check_result.returncode == 0:
        subprocess.run(command + ["-"], input=patch_data, check=True)
        print(f"Applied patch {patch_path} to {path}")
        return

    reverse_result = subprocess.run(
        command + ["--reverse", "--check", "-"],
        input=patch_data,
        capture_output=True,
    )
    if reverse_result.returncode == 0:
        print(f"Patch {patch_path} is already applied to {path}")
        return

    detail = check_result.stderr.decode(errors="replace").strip()
    raise RuntimeError(
        f"Patch {patch_path} cannot be applied to {path} and is not already applied. "
        f"Resolve the dependency changes before retrying.\n{detail}"
    )


def checkout_pinned_commit(path, branch, commit, fresh):
    git = ["git", "-C", path]
    resolve = git + ["rev-parse", "--verify", f"{commit}^{{commit}}"]
    pinned = subprocess.run(resolve, capture_output=True, text=True)
    if pinned.returncode != 0:
        subprocess.run(git + ["fetch", "origin", branch], check=True)
        pinned = subprocess.run(resolve, check=True, capture_output=True, text=True)
    pinned_commit = pinned.stdout.strip()

    status = subprocess.check_output(git + ["status", "--porcelain"], text=True)
    if status:
        raise RuntimeError(f"{path} has local changes. Preserve them before selecting {commit}.")
    head = subprocess.check_output(git + ["rev-parse", "HEAD"], text=True).strip()
    if head == pinned_commit:
        return
    if fresh:
        subprocess.run(git + ["checkout", "-B", branch, pinned_commit], check=True)
        return

    current_branch = subprocess.check_output(git + ["branch", "--show-current"], text=True).strip()
    if current_branch != branch:
        raise RuntimeError(f"{path} must be on {branch} to advance to {commit}.")
    fast_forward = git + ["merge-base", "--is-ancestor", head, pinned_commit]
    if subprocess.run(fast_forward).returncode != 0:
        raise RuntimeError(f"{path} cannot fast-forward to {commit}. Review its local history.")
    subprocess.run(git + ["merge", "--ff-only", pinned_commit], check=True)


def clone_or_update_repo(
    repo_url, path, ref=None, with_submodules=False, patch_path=None, commit=None
):
    if commit and (not ref or patch_path or not re.fullmatch(r"[a-f0-9]{40}", commit)):
        raise ValueError(f"Invalid pinned dependency for {path}: branch and full commit required")
    fresh = not os.path.exists(path)
    if fresh:
        clone = ["git", "clone"]
        if commit:
            clone += ["--branch", ref]
        subprocess.run(clone + [repo_url, path], check=True)
    else:
        # Reuse an existing dependency directory even when its origin changed
        # from the upstream repository to our working fork.
        subprocess.run(["git", "-C", path, "remote", "set-url", "origin", repo_url], check=True)
        if not commit:
            subprocess.run(["git", "-C", path, "fetch"], check=True)

    if commit:
        checkout_pinned_commit(path, ref, commit, fresh)
    elif ref:
        subprocess.run(["git", "-C", path, "checkout", ref], check=True)

    if with_submodules:
        subprocess.run(
            ["git", "-C", path, "submodule", "update", "--init", "--recursive"],
            check=True,
        )

    # 应用 patch
    if patch_path:
        patch_full_path = (
            patch_path
            if os.path.isabs(patch_path)
            else os.path.join(os.getcwd(), patch_path)
        )
        apply_repo_patch(path, patch_full_path)


def fetch_dependencies():
    script_dir = os.path.dirname(os.path.abspath(__file__))
    config_path = os.path.join(script_dir, "repos.json")

    with open(config_path) as f:
        repos = json.load(f)

    for repo in repos:
        repo_path = os.path.join(script_dir, repo["path"])
        branch = repo.get("branch")
        with_submodules = repo.get("with_submodules", False)
        patch = repo.get("patch")
        if patch and not os.path.isabs(patch):
            patch = os.path.join(script_dir, patch)
        clone_or_update_repo(
            repo["url"], repo_path, branch, with_submodules, patch, repo.get("commit")
        )


if __name__ == "__main__":
    fetch_dependencies()
