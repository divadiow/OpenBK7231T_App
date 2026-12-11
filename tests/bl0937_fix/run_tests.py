#!/usr/bin/env python3
"""Compile actual BL0937 and calibration sources against synthetic/hardware fixtures."""
import csv
import os
from pathlib import Path
import re
import shlex
import subprocess
import tempfile
import unittest

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]


def source(path):
    return re.sub(r'^\s*#include\s+"[^"]+"\s*$', '', path.read_text(), flags=re.M)


def capture_include():
    out = ['typedef struct { unsigned snapshot,calculation,snapshot_elapsed,v_elapsed,i_elapsed,raw_v,raw_c,raw_p,cf1; bool sel,inverted; float want_v,want_c,want_p; } capture_row_t;',
           'typedef struct { const char *name; float vcal,ical,pcal; unsigned count; const capture_row_t *rows; } capture_t;']
    descriptions = []
    for index, name in enumerate(('capture_low.csv', 'capture_load.csv', 'capture_quiet.csv')):
        lines = (HERE / name).read_text().splitlines()
        coefficients = next(line.split(',')[1:] for line in lines if line.startswith('# calibration,'))
        vcal, ical, pcal = map(float, coefficients)
        rows = list(csv.DictReader(line for line in lines if line and not line.startswith('#')))
        out.append('static const capture_row_t capture_rows_%d[] = {' % index)
        for row in rows:
            r = {k: int(v) for k, v in row.items()}
            expected = (r['raw_v'] * vcal * 500 / r['v_elapsed'],
                        r['raw_c'] * ical * 500 / r['i_elapsed'],
                        r['raw_p'] * pcal * 500 / r['snapshot_elapsed'])
            integers = [r[k] for k in ('snapshot_tick','calc_tick','snapshot_elapsed','v_elapsed','i_elapsed','raw_v','raw_c','raw_p','raw_cf1','sel','inverted')]
            out.append('{' + ','.join(str(v) + 'u' for v in integers) + ',' + ','.join(format(v,'.12e') + 'f' for v in expected) + '},')
        out.append('};')
        descriptions.append('{"%s",%sf,%sf,%sf,%du,capture_rows_%d}' % (name, format(vcal,'.12e'),format(ical,'.12e'),format(pcal,'.12e'),len(rows),index))
    out.append('static const capture_t captures[] = {' + ','.join(descriptions) + '};')
    return '\n'.join(out)


class BookkeepingTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.directory = tempfile.TemporaryDirectory(prefix='bl0937_fix_')
        cls.addClassCleanup(cls.directory.cleanup)
        temporary = Path(cls.directory.name)
        (temporary / 'captures.inc').write_text(capture_include())
        text = (HERE / 'fixture.c').read_text().replace('/* CALIBRATION_SOURCE */', source(ROOT / 'src/driver/drv_pwrCal.c')).replace('/* DRIVER_SOURCE */', source(ROOT / 'src/driver/drv_bl0937.c'))
        generated = temporary / 'fixture.c'
        generated.write_text(text)
        cls.executables = {}
        for name, enabled, newer in (('enabled',1,1),('disabled',0,1),('legacy_beken',1,0)):
            executable = temporary / name
            subprocess.run([*shlex.split(os.environ.get('CC','cc')), '-std=c11','-O2','-Wall','-Wextra','-Werror','-Wno-unused-parameter',
                            '-DENABLE_BL0937_TRACE='+str(enabled),'-DPLATFORM_BEKEN_NEW='+str(newer),
                            '-I'+str(ROOT/'src/driver'),str(generated),'-lm','-o',str(executable)],check=True)
            cls.executables[name] = executable

    def run_case(self, name):
        outputs = []
        for variant, executable in self.executables.items():
            result = subprocess.run([str(executable),name],capture_output=True,text=True)
            self.assertEqual(result.returncode,0,variant+': '+result.stderr)
            outputs.append(result.stdout)
        self.assertEqual(outputs[0],outputs[1], 'compiled tracing changed corrected readings/counter state')
        self.assertEqual(outputs[0],outputs[2], 'ALT versus legacy tracing guard changed corrected readings/counter state')


for case in ('windows','snapshot','zero','calibration','fractional','startup_wrap','reinit','finite_power','legacy','trace_init','capture_low','capture_load','capture_quiet'):
    setattr(BookkeepingTests,'test_'+case,lambda self,name=case:self.run_case(name))

if __name__ == '__main__':
    unittest.main(verbosity=2)
