#!/bin/bash
# Probe which C++ features a given compiler actually accepts, so the floor stated in
# REQUIREMENTS.md is measured rather than remembered.
#
#   tools/gcc-floor-probe.sh                     probe the compiler on PATH
#   tools/gcc-floor-probe.sh <user>@<target-host>  copy itself to that host and probe there
#
# Run it against both ends whenever the floor changes. The target is the floor:
# a feature that works on the dev host and not on the deployed machine is not available.
set -uo pipefail

probe() { # <label> <source>
  local label="$1" src="$2" out
  printf '  %-24s ' "$label"
  printf '%s\n' "$src" > /tmp/floorprobe.cpp
  if g++ -std=c++17 -fsyntax-only /tmp/floorprobe.cpp 2>/tmp/floorprobe.err; then
    echo "OK"
  else
    echo "NOT USABLE: $(grep -m1 -oE '(fatal error|error): [^"]*' /tmp/floorprobe.err | cut -c1-46)"
  fi
}

if [ $# -ge 1 ]; then
  host="$1"
  scp -q -o BatchMode=yes "$0" "$host:/tmp/gcc-floor-probe.sh" \
    && exec ssh -o BatchMode=yes "$host" 'bash /tmp/gcc-floor-probe.sh'
fi

echo "compiler: $(g++ --version | head -1)"
echo "machine : $(uname -srm)   libc: $(ldd --version 2>/dev/null | head -1 | grep -oE '[0-9]+\.[0-9]+$' || echo '?')"
echo

probe "std::filesystem" '#include <filesystem>
int main(){return std::filesystem::path("x").string().empty();}'
probe "std::optional"   '#include <optional>
int main(){std::optional<int> o=1;return !o.has_value();}'
probe "std::string_view" '#include <string_view>
int main(){std::string_view s="abc";return (int)s.size()-3;}'
probe "inline variable" 'inline int g_x = 3; int main(){return g_x-3;}'
probe "structured bindings" '#include <utility>
int main(){auto [a,b]=std::make_pair(1,2);return a+b-3;}'
probe "if constexpr"    'template<class T> int f(){ if constexpr(sizeof(T)>2) return 1; else return 0; }
int main(){return f<char>();}'
probe "shared_mutex"    '#include <shared_mutex>
int main(){std::shared_mutex m; m.lock_shared(); m.unlock_shared(); return 0;}'
probe "[[deprecated]] on a function" '[[deprecated("x")]] inline int g(){return 1;}
int main(){return g()-1;}'
probe "[[deprecated]] on an enumerator" 'enum e { A, [[deprecated("x")]] B = A };
int main(){volatile e v = B;(void)v;return 0;}'

# The shape the enum aliases in controller.hpp actually use (P2-13): valid as far back
# as C++98, which is why the deprecation there is a comment and not an attribute.
printf '  %-24s ' "enum alias + frozen vals"
cat > /tmp/floorprobe.cpp <<'EOF'
enum state { IDLE = 0, FORWARD = 2, BACKWARD = 5, ERROR = 0xff, CERROR = ERROR };
int main(){ volatile state s = CERROR; (void)s; return (ERROR==CERROR)?0:1; }
EOF
if g++ -std=c++98 -Wall -Wextra -pedantic -fsyntax-only /tmp/floorprobe.cpp 2>/dev/null; then
  echo "OK (c++98)"
else
  echo "NOT USABLE"
fi
