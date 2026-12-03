"""Score a saved navigation run with an explicit contract; never modifies the run."""

import argparse
import json
from pathlib import Path

from semantic_mapping.gazebo.contact_evidence import read_contact_audit
from semantic_mapping.gazebo.task_acceptance import (
    AcceptanceContract, evaluate_task, load_world_geometry,
)


def evaluate_run(run_dir, contract, contact_audit=None):
    """Read a run and score it; all filesystem/GT adaptation stays here."""
    report = json.loads((Path(run_dir) / 'result.json').read_text())
    if not isinstance(contract, AcceptanceContract):
        contract = AcceptanceContract.from_mapping(contract)
    case = report['case']
    if (case.get('expected') == 'navigation_success'
            and case.get('target_class') != contract.target_class):
        raise ValueError('Acceptance contract target_class does not match the recorded task')
    refs, occluders, skipped = load_world_geometry(case, contract.target_class)
    contact = read_contact_audit(contact_audit) if contact_audit is not None else None
    result = evaluate_task(report.get('recording') or {}, refs, occluders, contract, contact,
                           geometry_evidence=report.get('independent_geometry_evidence'),
                           skipped_occluders=skipped)
    if case.get('target_color'):
        pubs = report.get('metrics', {}).get('attribute_publications', [])
        result['attribute_publications'] = pubs
        result['requested_color'] = case['target_color']
        if not pubs or not all(x['matches'] for x in pubs):
            result.update(success=False, functional_success=False,
                          functional_stage='wrong_or_unresolved_attribute_publication',
                          stage='wrong_or_unresolved_attribute_publication')
    result.update(case_id=report.get('case_id'), benchmark_reason=report.get('reason'),
                  termination=(report.get('recording') or {}).get('termination'),
                  acceptance_version='explicit_target_navigation_v1',
                  input_run=str(Path(run_dir).resolve()))
    return result


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run-dir', type=Path, required=True)
    parser.add_argument('--contract', type=Path, required=True)
    parser.add_argument('--contact-audit', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args(argv)
    contract = json.loads(args.contract.read_text())
    result = evaluate_run(args.run_dir, contract, args.contact_audit)
    with args.output.open('x') as stream:
        json.dump(result, stream, indent=2, ensure_ascii=False, allow_nan=False)
        stream.write('\n')
    print(json.dumps({name: result[name] for name in (
        'case_id', 'functional_success', 'success', 'stage', 'safety')}))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
