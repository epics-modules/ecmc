#!/usr/bin/env python3
"""Compare the production interlock summary against legacy Boolean equations."""
from pathlib import Path
import os
import re
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1] / 'devEcmcSup/motion'
source = (root / 'ecmcAxisData.cpp').read_text()
start = source.index('int ecmcAxisData::setSummaryInterlocks() {')
end = source.index('  // printout interlock changes', start)
production = source[start:end] + '\n  return 0;\n}\n'
legacy = "  interlocks_.trajSummaryInterlockBWDEpics = interlocks_.driveSummaryInterlock\n                                        || interlocks_.axisErrorStateInterlock\n                                        || interlocks_.bwdLimitInterlock\n                                        || interlocks_.bwdSoftLimitInterlock\n                                        || interlocks_.cntrlOutputHLTrajInterlock\n                                        || interlocks_.lagTrajInterlock\n                                        || interlocks_.maxVelocityTrajInterlock\n                                        || interlocks_.velocityDiffTrajInterlock\n                                        || interlocks_.plcInterlock\n                                        || interlocks_.plcInterlockBWD\n                                        || interlocks_.encDiffInterlock\n                                        || interlocks_.safetyInterlock;\n  interlocks_.trajSummaryInterlockBWD = interlocks_.trajSummaryInterlockBWDEpics \n                                        || interlocks_.noExecuteInterlock;\n\n  interlocks_.trajSummaryInterlockFWDEpics = interlocks_.driveSummaryInterlock\n                                        || interlocks_.axisErrorStateInterlock\n                                        || interlocks_.cntrlOutputHLTrajInterlock\n                                        || interlocks_.fwdLimitInterlock\n                                        || interlocks_.fwdSoftLimitInterlock\n                                        || interlocks_.lagTrajInterlock\n                                        || interlocks_.maxVelocityTrajInterlock\n                                        || interlocks_.velocityDiffTrajInterlock\n                                        || interlocks_.plcInterlock\n                                        || interlocks_.plcInterlockFWD\n                                        || interlocks_.encDiffInterlock\n                                        || interlocks_.safetyInterlock;\n  interlocks_.trajSummaryInterlockFWD = interlocks_.trajSummaryInterlockFWDEpics \n                                        || interlocks_.noExecuteInterlock;\n\n"
drive = production[production.index('  interlocks_.driveSummaryInterlock ='):
                   production.index('  // Both directions')]
fields = sorted(set(re.findall(r'interlocks_\.(\w+)', production)))
outputs = ['driveSummaryInterlock', 'trajSummaryInterlockBWDEpics',
           'trajSummaryInterlockFWDEpics', 'trajSummaryInterlockBWD',
           'trajSummaryInterlockFWD']
inputs = [field for field in fields if field not in outputs]
program = '#include <cassert>\n#include <cstdint>\nstruct Interlocks {\n'
program += ''.join('  bool ' + field + ' = false;\n' for field in fields)
program += '};\nstruct ecmcAxisData { Interlocks interlocks_; int setSummaryInterlocks(); };\n'
program += production
program += 'void legacySummary(Interlocks &interlocks_) {\n' + drive + legacy + '}\n'
program += 'int main() {\n'
program += '  for (uint32_t mask=0; mask < (uint32_t(1) << ' + str(len(inputs)) + '); ++mask) {\n'
program += '    ecmcAxisData axis;\n'
for i, field in enumerate(inputs):
    program += f'    axis.interlocks_.{field} = (mask >> {i}) & 1;\n'
program += '    auto expected = axis.interlocks_;\n    legacySummary(expected);\n    axis.setSummaryInterlocks();\n'
for field in outputs:
    program += f'    assert(expected.{field} == axis.interlocks_.{field});\n'
program += '  }\n}\n'
with tempfile.TemporaryDirectory() as directory:
    cpp = Path(directory) / 'summary.cpp'
    exe = Path(directory) / 'summary'
    cpp.write_text(program)
    subprocess.run([os.environ.get('CXX', 'c++'), '-std=c++17', '-O2',
                    '-Wall', '-Wextra', '-Werror', str(cpp), '-o', str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
print(f'Interlock summary: all {1 << len(inputs)} input combinations match legacy equations.')
