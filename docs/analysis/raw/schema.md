# Extraction schema (problem register)

Goal: a register of every PROBLEM (defect, failed test/gate, unexpected measurement, mis-estimate, tooling bug, process/traceability issue) that the given sources record, plus what was hypothesised about its cause, what was confirmed or rejected, what was fixed, and what limitations remain.

Do NOT list pure design choices that never addressed a problem (e.g. "we use 50 Hz") unless they were taken because of an observed problem. A decision entry (D-n) that responds to an observation counts as a problem.

For each problem write one block, in English, exactly:

### <short title>
- Sources: file:line for each place (use `grep -n`), D-/REQ-/H-IDs, commit hashes named
- Phase / date: phase number and date of observation
- Observation: the symptom with the numbers as written (units!)
- Hypotheses: one bullet per candidate cause the sources mention, each tagged [CONFIRMED] / [REJECTED] / [OPEN] / [UNTESTED-ASSUMED] and with the evidence the source gives (test, log file, measurement). If the source asserts a cause without evidence, tag [UNTESTED-ASSUMED].
- Fix / action: what was changed (parameter ID+value, code, mechanics, procedure), commit if named
- Verification: how the fix was verified (host test name, vehicle run, gate) and the result; "none recorded" if none
- Status: FIXED-VERIFIED / FIXED-UNVERIFIED (host only or not flashed) / MITIGATED / OPEN / WONTFIX
- Limitations / residuals: what the sources say remains, ceilings, caveats
- Contradictions: anything in your sources that disagrees with another statement (different numbers, status claimed done in one place and open in another). Quote both with file:line.

Rules: quote numbers verbatim; never invent values; if unsure write "unclear". Keep each block compact. Read the files fully (they have very long lines; use Read with offset/limit or sed). Write the result to the output file given in your prompt, then reply with only: number of problems, and the list of titles with status, plus all contradictions you found.
