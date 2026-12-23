# Agent instructions (Codex, Antigravity, Claude Code)

Kaam shuru karne se pehle **sirf ye do files** padho:
1. [`CONTEXT.md`](CONTEXT.md) — project, hardware, final decisions, safety rules (kabhi nahi todne)
2. [`HANDOFF.md`](HANDOFF.md) — abhi ki haalat, agla kaam, physical gates, open questions

Token bachao:
- Code dhoondhna ho to pehle [`CODE_MAP.md`](CODE_MAP.md) mein grep karo, phir sirf wahi file, sirf zaroori hissa.
- [`test-results/`](test-results/README.md) aur `reports/` tabhi kholo jab kaam usi cheez ka ho. Purana log har baar **mat** padho.
- Bade badlav se pehle asar dekho: `code-review-graph update`, phir `code-review-graph impact --files <file> --detail-level compact`.

Har test ke baad:
- `test-results/YYYY-MM-DD-<kya>.md` nayi file: nateeja, kaise jaancha, number (pehle → baad), mili dikkatein, kya **nahi** hua. Suchi `test-results/README.md` mein ek line.
- Number sirf asli. Jo nahi naapa, wo "nahi naapa" likho.

Session khatam karne se pehle:
- `HANDOFF.md` update karna mandatory hai (chhota rakho).
- Files badli/jodi hon to `node tools/code-map.mjs`.
