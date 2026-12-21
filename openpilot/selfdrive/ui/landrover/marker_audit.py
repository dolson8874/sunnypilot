"""Read an observer's bounded audit without repeating or authorizing selection."""


def publication_audit(snapshot, now_ns):
  proof = snapshot[10] if snapshot is not None and len(snapshot)>10 else None
  audit = proof.get('selection_audit') if isinstance(proof,dict) else None
  if not isinstance(audit,dict):
    return None,'NO_OBSERVER_AUDIT'
  stamp = audit.get('audit_ns')
  if type(stamp) is not int or not 0 <= stamp <= now_ns:
    return None,'INVALID_OBSERVER_AUDIT_TIME'
  publication = snapshot[3]
  if (publication is None or audit.get('selection_audit_publication') != publication._asdict()
      or audit.get('source_epoch') != snapshot[9]):
    return None,'OBSERVER_AUDIT_IDENTITY_MISMATCH'
  rows = audit.get('candidates')
  if not isinstance(rows,(tuple,list)) or len(rows)>40:
    return None,'INVALID_OBSERVER_AUDIT_BOUND'
  # Old audits may be useful evidence, but retain their actual time/source.
  # Current accepted_candidate/pending/expiry checks do not use this object.
  return audit,None


def compact_audit_values(selection):
  """Worker-only exact value deduplication; retain source ownership and clocks."""
  if not isinstance(selection,dict):
    return selection
  audit, decision = selection.get('sample'), selection.get('decision')
  if (not isinstance(audit,dict) or not isinstance(decision,dict)
      or audit.get('audit_source') != 'observer_accepted_publication' or 'value_references' in audit):
    return selection
  fields = ('motion','corridor','boundary_policy','candidate_ranking','shared_path_evidence',
            'assignment_geometry','stationary_tracking','radar_distance_basis')
  references = {name: 'selection.decision.'+name for name in fields
                if name in audit and name in decision and audit[name] == decision[name]}
  if not references:
    return selection
  compact = {k:v for k,v in audit.items() if k not in references}
  compact.update(value_references=references,value_reference_revision=1)
  return {**selection,'sample':compact}
