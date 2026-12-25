# ZipDepth: Redmi par raftaar (2026-12-25)

**Nateeja:** Redmi Note 7 Pro par kaam ke layak tez. **App mein abhi nahi joda**: doori kitni sahi batata hai, wo nahi naapa.

Ek tasveer se gehrai batane wala chhota model (24.8 MB). Alag test app, onnxruntime 1.32.0, har line 10 baar ka beech wala number (sabse dheema).

| Size | CPU 2 core | CPU 4 core | XNNPACK 2 | XNNPACK 4 | NNAPI |
|---|---|---|---|---|---|
| 192×256 | 57 ms (77) | 106 (170) | 57 (67) | 63 (77) | 307 (339) |
| 256×320 | 93 (95) | 104 (110) | 86 (136) | 100 (104) | 505 (574) |
| 384×384 | 167 (169) | 175 (178) | 148 (151) | 166 (172) | 863 (904) |

- 2 core sabse achhe; NNAPI bahut dheema.
- Simulator ki 5 tasveerein aankh se dekhi: patle khambe aur dabbe alag dikhte hain, dhundhli aur andheri mein bhi. Andhera + sapaat farsh + insaan wali tasveer mein do chhote size farsh ko galat samajhte hain.

**Nahi naapa:** AndroPi ke saath chalte hue raftaar, garmi, battery, doori ki galti, asli camera ki tasveer.

**Niyam agar joda:** sirf rok ya door rakh sakta hai, "khaali" kabhi nahi bolega.
