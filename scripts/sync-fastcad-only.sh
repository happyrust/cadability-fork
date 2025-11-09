#!/usr/bin/env bash
set -euo pipefail

# 将 CADability 仓库中 fastcad-rs 子目录的历史拆分为独立分支 fastcad-only
# 并推送到远端 fastcad（https://github.com/happyrust/fastcad-rs）的 fastcad-only 分支。

REMOTE_NAME=${1:-fastcad}
SUBTREE_PREFIX="fastcad-rs"
BRANCH_NAME="fastcad-only"

echo "[sync] 当前分支: $(git branch --show-current 2>/dev/null || echo detached)"

if [[ $(git branch --show-current 2>/dev/null) != "master" ]]; then
  echo "[sync] 请在 master 分支上执行。当前将尝试自动切换并更新 master…"
  git checkout master
fi

echo "[sync] 更新 origin/master…"
git pull --ff-only origin master || {
  echo "[sync] 无法 fast-forward 更新 origin/master，请手动处理后重试。"; exit 1;
}

echo "[sync] 移除可能存在的旧本地分支 ${BRANCH_NAME}…"
git branch -D "${BRANCH_NAME}" 2>/dev/null || true

echo "[sync] 基于子目录 ${SUBTREE_PREFIX} 拆分历史到 ${BRANCH_NAME}…（耗时较长）"
git subtree split --prefix="${SUBTREE_PREFIX}" -b "${BRANCH_NAME}"

echo "[sync] 推送 ${BRANCH_NAME} -> ${REMOTE_NAME}/${BRANCH_NAME}…"
git push "${REMOTE_NAME}" "${BRANCH_NAME}:${BRANCH_NAME}"

cat <<EOF

[sync] 完成。

后续可在 GitHub 发起 PR：
- 分支：${REMOTE_NAME}/${BRANCH_NAME}
- 链接（示例）：https://github.com/happyrust/fastcad-rs/pull/new/${BRANCH_NAME}

如需用 ${BRANCH_NAME} 强制覆盖远端 master（有风险，需确认）：
  git push --force "${REMOTE_NAME}" "${BRANCH_NAME}:master"

EOF

