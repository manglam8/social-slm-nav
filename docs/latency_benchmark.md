# T1.8 Ollama latency benchmark

This tool is independent of the production A0 client. It sends non-streaming
`/api/generate` requests with temperature 0 and a JSON schema requiring a
`decision` of LEFT, RIGHT or STRAIGHT. It never changes server settings or downloads
models. Run from the repository root with existing Python dependencies.

## Recording protocol

`--n` is the positive number of **timed calls per model**. Models run sequentially
in the supplied order. `--warmup` is an exact nonnegative count per model (default
3); warmups cycle through the prompt set if necessary. Warmups are recorded with
`phase=warmup`, excluded from timed statistics, and failures produce warnings and
summary counts. Failed warmups do not abort timed calls: inspect these warnings
before accepting a run. There are no automatic retries.

Protocol `s1-s2-v1` preserves the original seed-0 distribution and wording. It
alternates S1 (same direction) and S2 (opposite direction), drawing x uniformly
from [2,9], y from [-1,1], and vx from [0.3,0.9] for S1 or -[0.8,1.4] for S2;
vy is zero. Distance and speed render to one decimal, with the original 0.2 m
side deadband. The 100-prompt set contains 50 S1 and 50 S2 entries. The 10-prompt
set is its exact prefix. `--seed` defaults to 0; changing it is an explicit change
of experimental configuration.

Each run archives exact prompts, indices, scenarios, seed and protocol in
`prompts.json`. Its canonical UTF-8 serialization (sorted keys, indent 2, trailing
newline) is hashed with SHA-256 and recorded in `metadata.json`. The frozen
100-prompt seed-0 hash is:

```
fd401e766112cb0ecc2ad506817d42cdfdfe4b316c7c0a84b2ae222ca99e9087
```

Use `--prompt-set PATH/prompts.json` on another machine, together with the same
`--n` and `--seed`. The archive must match the frozen protocol exactly; mismatches
fail before any calls. The new run archives the same canonical bytes and hash.

## Output and durability

A run writes `runs/latency/<label>/` containing:

- `calls.csv`: one row for every completed warmup or timed request, including
  failures. Every row is flushed and fsynced before the next call.
- `prompts.json`: the exact ordered timed prompt set.
- `metadata.json`: configuration, timestamps/status, prompt and script hashes,
  Python/Requests versions, client OS/CPU, operator-reported server hardware,
  request schema/options, Ollama version and `/api/tags` snapshots (model names
  and digests when available). `/api/ps` snapshots follow the first and last
  call of each phase for each model; snapshots have capture times.
- `summary.csv`: statistics computed by reading `calls.csv`, including partial
  results on a handled interruption or exception. Check metadata status and
  `n` against `expected_n`; `completed` means all requests finished, not that
  all answers succeeded.

Labels must start with an ASCII letter/digit and contain only ASCII letters,
digits, `_` or `-` (maximum 80 characters). Existing run directories and legacy
flat `<label>.csv` or `<label>_summary.csv` reserve the label: reruns fail rather
than overwrite. Choose a fresh label. Labels are not automatically timestamped.
The original `local-smoke.csv` and `local-smoke_summary.csv` remain untouched.

KeyboardInterrupt preserves completed records and writes a partial summary. A
hard kill/power loss cannot run cleanup: completed fsynced rows remain, but a
summary may be absent and metadata may still say `running`. An in-flight call is
not a completed record. To recompute a summary from persisted records:

```python
from pathlib import Path
from tools.bench_latency import summarize
print(summarize(Path("runs/latency/LABEL/calls.csv"),
                ["qwen2.5:0.5b", "llama3.2:1b", "llama3.2:3b"], expected_n=100))
```

## Fields and statistics

`total_duration` stores the server's original nonnegative integer **nanoseconds**;
`eval_count` and `prompt_eval_count` retain server token counts. Missing/malformed
metadata is blank and diagnosed in `metadata_error`, including for invalid
answers. `wall_s` stores the full Python float representation of client
`perf_counter` elapsed seconds, including HTTP and response validation. Exact
prompt text, character length, scenario, raw generated response, decision,
validity and call errors are separate columns. For an HTTP/outer-envelope failure,
`raw` retains the available HTTP body. CSV quoting preserves multiline JSON;
use a CSV reader rather than counting physical lines.

`valid` means a complete non-streaming response parses as a JSON object with an
allowed decision. Additional JSON fields are allowed, matching A0's schema.
A **successful call** also requires no call error and all three valid metadata
fields. Missing metadata can therefore give valid rate 1.0 and a nonzero failure
count. Failure count is timed calls minus successful calls. Warmup failures have
their own count.

Both `all_*` and `successful_*` median/p90 use client `wall_s` from saved timed
rows. All-call statistics include failed-request durations; successful-call
statistics exclude failures as defined above. Median uses the usual midpoint;
p90 linearly interpolates sorted values at index `(n-1)*0.9`. No statistics are
rounded. Valid rate is valid decisions divided by completed timed calls. Empty
populations have blank statistics/rate; they are not zero-latency results.

## Placement and review

`--machine` names the **Ollama server machine**. `--execution cpu|gpu|unknown` is
a requested execution label, not measured proof. `--server-os`, `--server-cpu`
and `--server-gpu` are operator-reported hardware, defaulting to `unverified`.
Client OS/CPU are collected separately, since a remote server or a Windows
Ollama server accessed from WSL may have a different environment.

Placement is explicitly `unverified`. Preserve contemporaneous `ollama ps`
observations via `--placement-evidence`; the tool also archives raw API snapshots
for review. Neither a user label nor a GPU's presence certifies full GPU offload.
Review `size_vram`, residency and CPU/GPU split with Kumar, and report partial
offload explicitly. Version/tag/placement probes are best-effort; their failures
are recorded and do not suppress call records. Warmups and probes add overhead
between measured calls. The Requests timeout is a connect/read timeout, not a
strict whole-request deadline.

The completed **10-prompt CPU verification** used this historical command
(the label is occupied; choose a new label for any authorized repeat):

```bash
python3 tools/bench_latency.py \
  --models qwen2.5:0.5b llama3.2:1b llama3.2:3b \
  --n 10 --warmup 3 --seed 0 \
  --label local-cpu-verify10-01 --machine kevin-ultra5-wsl \
  --execution cpu --server-os 'WSL Ubuntu 22.04' \
  --server-cpu 'Intel Core Ultra 5 225U'
```

The server was confirmed as the local WSL `ollama.service`, listening on loopback,
on Ubuntu 22.04.5 and an Intel Core Ultra 5 225U. The verification's OS argument
used the shorter equivalent label `WSL Ubuntu 22.04`. Its evidence is in
[`local-cpu-verify10-01`](../runs/latency/local-cpu-verify10-01/):
[calls](../runs/latency/local-cpu-verify10-01/calls.csv),
[summary](../runs/latency/local-cpu-verify10-01/summary.csv),
[metadata](../runs/latency/local-cpu-verify10-01/metadata.json), and
[prompts](../runs/latency/local-cpu-verify10-01/prompts.json).
It contains 30 valid timed responses, zero failures and 9 successful excluded
warmups. Median/p90 wall times were 0.4694/0.4957 s (Qwen), 0.7285/0.8245 s
(Llama 1B), and 1.5485/1.6061 s (Llama 3B).

## Completed local CPU results

Owner: Kevin. Reviewer: Kumar. Recorded November 3, 2026, 19:37:43–19:43:14 UTC.
Machine label: `kevin-ultra5-wsl`; Intel Core Ultra 5 225U; WSL Ubuntu 22.04.5;
Ollama 0.40.8. This is the local laptop CPU result.

| Model | Quantization | Timed calls | Median wall time (s) | Interpolated p90 (s) | Valid rate | Failures |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| qwen2.5:0.5b | Q4_K_M | 100 | 0.5264 | 0.5603 | 100% | 0 |
| llama3.2:1b | Q8_0 | 100 | 0.7256 | 1.2588 | 100% | 0 |
| llama3.2:3b | Q4_K_M | 100 | 1.4709 | 1.6156 | 100% | 0 |

Values above are rounded for display; the CSV retains full precision. All-call
and successful-call statistics are identical. Exactly 300 timed calls and 9
successful warmups were recorded. Each model used the same 50 S1 and 50 S2
prompts, temperature 0 and the structured decision schema. All records have
nanosecond `total_duration`, token counts and valid JSON decisions; no call or
metadata errors occurred. Validity measures output format, not navigation
correctness: Qwen returned LEFT for all 100 prompts.

Official evidence (one original copy of each artifact):

- [calls.csv](../runs/latency/local-cpu-100-01/calls.csv)
- [summary.csv](../runs/latency/local-cpu-100-01/summary.csv)
- [metadata.json](../runs/latency/local-cpu-100-01/metadata.json)
- [prompts.json](../runs/latency/local-cpu-100-01/prompts.json)

The official prompt SHA-256 is the frozen 100-prompt hash above. The verification
archive hash is `66076cd8af9f4d23579078b5c7368bf8e3a46bcada1756bcc6710272260e55f6`;
it differs because it contains only the first 10 prompts, which match exactly.
Model digests and the benchmark script hash are archived in both manifests.

The official run used this historical command (do not rerun its occupied label):

```bash
python3 tools/bench_latency.py \
  --models qwen2.5:0.5b llama3.2:1b llama3.2:3b \
  --n 100 --warmup 3 --seed 0 \
  --label local-cpu-100-01 --machine kevin-ultra5-wsl --execution cpu \
  --server-os 'WSL Ubuntu 22.04.5' --server-cpu 'Intel Core Ultra 5 225U'
```

CPU execution is supported by contemporaneous `ollama ps` reports of 100% CPU
and 12 archived `/api/ps` snapshots showing zero VRAM for the corresponding
model. CLI observations are recorded in the review conversation; API snapshots
are the committed evidence. The manifests retain `placement.status=unverified`
and empty user evidence because the tool does not automatically certify backend
placement. These observations do not prove continuous placement between samples.

The official and verification CSV summaries were independently recomputed from
persisted rows using median and linear p90 interpolation. The prompt archive was
regenerated byte-for-byte and its hash verified. The two original legacy smoke
CSVs remain unchanged locally and are excluded from the proposed PR because the
newer verification and official artifacts supply the review evidence. The two
committed prompt archives belong to separate runs, rather than copied exports;
the small verification archive preserves its original run hash.

## Acceptance status and pending YorkU runs

The CPU portion satisfies the supplied T1.8 requirements: three models, 100 timed
calls each, fixed S1/S2 prompts, temperature 0/schema, complete per-call records,
median/p90/validity statistics, machine labels and a separate 10-prompt
verification. Kumar's independent review remains pending. The project-plan file
is not present in this checkout; this mapping uses the task requirements supplied
for T1.8 and does not claim a separate plan sign-off.

Both the **YorkU server CPU baseline** and **YorkU RTX 2060 GPU benchmark** are
pending. No server measurements are included, so T1.8's combined CPU/GPU
acceptance remains open. The supplied server inventory is an i9-10900F, RTX 2060
6 GB, 32 GB RAM and Ubuntu 24.04; access, installed software and runtime hardware
have not been verified. No connection or configuration was performed.

For those future runs, confirm access/software separately, then reuse the exact
100-prompt archive, seed, model order, warmup count and model digests. Give server
CPU and GPU runs distinct labels and placement evidence, and record partial GPU
offload explicitly. Comparing CPU and GPU on the same server helps distinguish
backend effects from the laptop/server hardware difference. Keep competing
workloads low and record environmental differences. Temperature 0 does not
guarantee identical answers or timings across hardware/software versions.

The recorded runtime used Python 3.10.12 and Requests 2.25.1, which is below the
repository's declared Requests minimum (2.28). The run succeeded and metadata
retains this discrepancy; no package was installed or changed. Future runs should
record the actual dependency versions and disclose any differences.

`runs/latency/` CSV/JSON outputs are eligible for Git tracking under the current
ignore rules (`*.raw.jsonl` remains ignored). Review output before sharing or
staging. URLs containing credentials, queries, fragments or non-root paths are
rejected and URLs are omitted from metadata. Do not put secrets in free-text
labels/evidence. Benchmarks do not stage or commit their artifacts.

Offline tests:

```bash
python3 -B -m pytest -q -p no:cacheprovider tools/tests/test_bench_latency.py
```
