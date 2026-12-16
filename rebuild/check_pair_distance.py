"""Compare one physical distance with the recorded camera and FK estimates."""
import argparse
import json
from pathlib import Path
import numpy as np

from rebuild.kinematics import ROOT


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--samples', nargs=2, type=int, required=True, metavar=('FIRST', 'SECOND'))
    parser.add_argument('--measured-cm', type=float, required=True)
    args = parser.parse_args()
    if not np.isfinite(args.measured_cm) or args.measured_cm <= 0:
        raise SystemExit('Measured distance must be positive and finite')
    folder = ROOT/'data/user_verification'
    report = json.loads((folder/'workspace_robot_registration.json').read_text())
    requested = sorted(args.samples)
    match = next((item for item in report['pairwise_distances'] if item['samples'] == requested), None)
    if match is None:
        raise SystemExit('Sample pair not present in registration report')
    measured_mm = args.measured_cm * 10
    result = {'sample_pair':requested, 'measured_mm':measured_mm,
              'workspace_estimate_mm':match['workspace_distance_mm'],
              'fk_xy_estimate_mm':match['fk_distance_mm'],
              'workspace_minus_measured_mm':match['workspace_distance_mm']-measured_mm,
              'fk_minus_measured_mm':match['fk_distance_mm']-measured_mm,
              'contact_points_verified':False, 'calibration_verified':False,
              'note':'Physical measurement and contact alignment uncertainty are unknown; this comparison does not isolate a unique cause.'}
    (folder/'measured_distance_check.json').write_text(json.dumps(result,indent=2))
    print(json.dumps(result,indent=2))


if __name__ == '__main__':
    main()
