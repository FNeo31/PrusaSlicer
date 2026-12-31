#!/usr/bin/env python3
"""Safety regression for the head-import-only edition: no unverified output modes."""
import argparse
import subprocess
p=argparse.ArgumentParser(description=__doc__);p.add_argument('slicer');a=p.parse_args()
# These used to be exposed in experimental builds. They must be rejected by
# the actual parser, not merely hidden in the GUI. No physical print generated.
for flag in ('--nonplanar-top-enabled','--nonplanar-z-fuzzy-enabled','--nonplanar-curved-layers-enabled'):
    r=subprocess.run([a.slicer,flag,'--help-fff'],capture_output=True,text=True)
    assert r.returncode!=0 and 'Unknown option' in r.stderr+ r.stdout,(flag,r.returncode,r.stdout,r.stderr)
r=subprocess.run([a.slicer,'--help-fff'],capture_output=True,text=True)
for flag in ('--nonplanar-top-enabled','--nonplanar-z-fuzzy-enabled','--nonplanar-curved-layers-enabled'):
    assert flag not in r.stdout+r.stderr,flag
print('Import-only edition: all three unverified non-planar printing modes unavailable.')
