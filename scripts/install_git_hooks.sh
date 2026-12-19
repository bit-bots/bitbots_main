#!/bin/sh
# Installs git hooks that run the pre-commit checks inside the Pixi format environment.
#
# A plain `pre-commit install` creates hooks that run with the host PATH, where
# the formatters from the Pixi environment, such as clang-format and cargo, are
# missing. These hooks run pre-commit through Pixi instead, so they use the same
# tools as `pixi run format` and CI.
set -eu

marker="# Installed by scripts/install_git_hooks.sh"
hooks_dir="$(git rev-parse --path-format=absolute --git-path hooks)"
mkdir -p "$hooks_dir"

install_hook() {
  hook="$hooks_dir/$1"
  if [ -e "$hook" ] && ! grep -q -e "$marker" -e "pre-commit.com" "$hook"; then
    mv "$hook" "$hook.backup"
    echo "Moved your existing $1 hook to $hook.backup"
  fi
  cat > "$hook" <<EOF
#!/bin/sh
$marker
# Run 'pixi run install_hooks' to update it.
exec pixi run --manifest-path "\$(git rev-parse --show-toplevel)/pixi.toml" -e format \\
  pre-commit run --hook-stage $1 $2
EOF
  chmod +x "$hook"
  echo "Installed the $1 hook at $hook"
}

install_hook pre-commit ''
install_hook commit-msg '--commit-msg-filename "$1"'
install_hook post-checkout '--from-ref "$1" --to-ref "$2" --checkout-type "$3"'
