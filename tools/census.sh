#!/bin/zsh
ROOT=${0:A:h:h}
# Compile fork sources one by one against the Zephyr shim with real BL702 flags; report errors.
# usage: census.sh receiver|tracker [file...]
ROLE=$1; shift
P=$ROOT/firmware
CMD=$(python3 -c "
import json,shlex
d=json.load(open('$ROOT/firmware/examples/rftest/build/compile_commands.json'))
c=[x for x in d if x['file'].endswith('rftest/main.c')][0]['command']
a=shlex.split(c)
out=[];skip=False
for i,x in enumerate(a):
    if skip: skip=False; continue
    if x in ('-o','-c'): skip=True; continue
    if x.endswith('main.c') or x.startswith('-MD') or x in ('-MF','-MT'): continue
    if x=='-include': skip=True; continue
    out.append(x)
print(' '.join(shlex.quote(x) for x in out))")
INC="-I$P/zcompat/include -I$P/fork/$ROLE/src -I$P/platform/include -I$P/platform/include/$ROLE -include $P/cfg/autoconf_$ROLE.h -include $P/cfg/autoconf_extra_$ROLE.h"
[[ $ROLE == tracker ]] && INC="$INC -I$P/fork/tracker/vqf-c/src"
if (( $# == 0 )); then
  files=(${(f)"$(cd $P/fork/$ROLE/src && find . -name '*.c' | sort)"})
  files=(${files#./})
else
  files=($@)
fi
mkdir -p /tmp/census_$ROLE
for f in $files; do
  out=/tmp/census_$ROLE/${f//\//_}.log
  eval "$CMD $INC -fsyntax-only -fmax-errors=50 $P/fork/$ROLE/src/$f" > $out 2>&1
  n=$(grep -c "error:" $out)
  printf "%3d %s\n" $n $f
done
