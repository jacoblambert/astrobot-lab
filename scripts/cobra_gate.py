#!/usr/bin/env python3
# Copyright 2026 Astrobot contributors
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""
Filter one file's Cobra summary (stdin) through the recorded deviations.

Usage: cobra_gate.py <deviations file> <source file under astrobot-lab/src>

Cobra prints one line per rule with findings, ``  1: Shadow, 2 patterns :: caption``. A line is
printed, which fails the check, when the rule has more patterns than the deviations allow for
this file: ``<rule> <file or *> <count or ->``, where ``-`` waives the rule.
"""
import re
import sys


def main():
    allowed = {}
    for line in open(sys.argv[1]):
        fields = line.split('#')[0].split()
        if len(fields) == 3:
            allowed[(fields[0], fields[1])] = fields[2]
    name = sys.argv[2]
    for line in sys.stdin:
        match = re.match(r'\s*\d+: (\w+), (\d+) patterns :: (.*)', line)
        if not match:
            continue
        rule, count, caption = match.group(1), int(match.group(2)), match.group(3)
        limit = allowed.get((rule, name), allowed.get((rule, '*'), '0'))
        if limit != '-' and count > int(limit):
            print(f'{name}: {rule}, {count} patterns ({limit} allowed) :: {caption}')


if __name__ == '__main__':
    main()
