## class-diagram-type-hints-per-class: Resolve the type hints of a class once for all its fields
Draft PR from fork branch, origin=Tigul. No API break; no labels set.
Plan: WrappedClass.type_hints resolves the hints of all fields once; the namespace helpers move onto WrappedClass; ORM build 134 s -> 104 s with identical output.
Done: failing test first, change, krrood class diagram/ormatic/eql/symbol_graph/patterns/ontomatic tests green (one mypy failure also on main), format and check clean, pushed 941bb176b5.
Next: count_finished_modules (utils.py, called about 57000 times by failed name lookups) is the next ORM build hotspot; ask before touching.
