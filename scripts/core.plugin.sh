### Environment and aliases of the Bit-Bots core stack (sourced by the pixi activation)

_bb_workspace="${PIXI_PROJECT_ROOT:-$(pwd)}"

# Python packages of the workspace are used from the source tree (like `bb launch` does), so changes apply without
# reinstalling. A package is a directory with a manifest that contains a Python package of the same name, or Python
# packages in its python/ directory (the bindings of bitbots_core, independent of the environment they were built in).
_bb_python_roots() {
  find "$_bb_workspace/src" \
    \( -name target -o -name build -o -name install -o -name log -o -name node_modules -o -name __pycache__ -o -name '.?*' \) -prune \
    -o \( -name Cargo.toml -o -name pyproject.toml -o -name package.toml \) -print 2>/dev/null | sort |
    while read -r manifest; do
      dir="$(dirname "$manifest")"
      [ -f "$dir/$(basename "$dir")/__init__.py" ] && printf '%s:' "$dir"
      # Packages with the Python sources in python/ (maturin bindings, the compiled module is built into it)
      for init in "$dir"/python/*/__init__.py; do
        [ -f "$init" ] && printf '%s:' "$dir/python" && break
      done
    done
}
export PYTHONPATH="$(_bb_python_roots)${PYTHONPATH:-}"

# Binaries of the Rust crates (`bb`, the nodes) built by `pixi run build`
export PATH="$_bb_workspace/target/release:$PATH"

# Sets the domain of the core stack (isolates independent systems, e.g. robots in a simulated team)
bid() {
  export BB_DOMAIN_ID="$1"
  echo "BB_DOMAIN_ID set to $BB_DOMAIN_ID"
}

_bb_setup_aliases() {
  alias cdc='cd "$_bb_workspace"'
  alias psh='cdc && pixi shell'

  # bb aliases
  alias bl='bb launch'
  alias bnl='bb node list'
  alias btl='bb topic list'
  alias bte='bb topic echo'
  alias bth='bb topic hz'
  alias btp='bb topic pub'
  alias bpl='bb param list'
  alias bpg='bb param get'

  # build, test and clean
  alias cba='cdc && pixi run build'
  alias ct='cdc && pixi run test'
  alias cca='cdc && pixi run clean'

  # deploy_robots tool aliases
  alias dp='pixi run deploy --sync --build --print-bit-bot'
  alias dpfull='dp --install --configure'
  alias dpclean='dp --clean'
  alias dplo='dp --skip-local-repo-check'
}

_bb_setup_aliases
