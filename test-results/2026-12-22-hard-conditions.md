# Mushkil halaat: dhundhla, hilta, andhera (2026-12-22)

**Nateeja:** saaf halaat mein chala; blur, shake aur dark mein pehle nahi, sudhaar ke baad blur aur shake theek, dark aadha.

> Phone/PC par app asli thi, robot aur kamra nakli (simulator). **Asli robot ka saboot nahi hai.**

**Kaise:** PC par app ki poori chain (`SimAutonomyBench`), sirf camera. Phir Redmi Note 7 Pro + simulator.

## Pehle (sudhaar se pehle, PC)
| Halat | Goal 1.5 m | Chalte-chalte dabba (goal 2 m) |
|---|---|---|
| saaf | 3/3 (~7.7 s) | 1/1; pehle fixes ke baad 3/4 |
| blur | 1/1 | 0/2, dono baar E-STOP |
| shake | 0/1 | 0/1 |
| saada farsh | naap nahi paata | 0/1 |
| dark | 0/1 | 0/1 |
| chalta insaan | 1/1 | nahi chalaya |

## Mili dikkatein aur ilaaj
| Dikkat | Ilaaj | Pehle → baad |
|---|---|---|
| Ek dhundhli tasveer par poora E-STOP (`ba837e0`) | Turant ruko, E-STOP tabhi jab lamba chale | goal nahi mit-ta |
| Phone hilne se doori galat (`8085e6c`, `e47ab7a`, `7aa33f5`) | Hilna gyro aur farsh se alag kiya | 0.58 → 0.97 m (asli 0.98); goal 5/5 |
| Andhere mein doori galat (`9d36dca`) | Shor wali tasveer ka alag tareeka | 0.24 → 0.94 m (asli 0.97) |
| Chal padte waqt khoti doori (`81d73e3`) | Naapa hua kadam 0 nahi likha jaata | galti 0.09 → 0.05 m, 0.08 → 0.04 m |
| Saade farsh par goal se aage nikal gaya (`fe2662e`) | Stall guard har chhote stop par dobara shuru nahi hota | 0.59 m aage nikalna → 0.43 m par rukna |

## Kya theek nahi hua
- Dark mein dabba: Redmi par 0/1.
- blur + shake + BO motor + tilt ek saath: nahi pahuncha.
- `andropi-sim-8` ne Redmi par hilte hue dabbe ko **ek baar chhua** (9 dabbe wali drives mein 1). `andropi-sim-9`: 6/6 goal, 0 takkar, sabse paas 0.10 m.

## Aazmaya aur hataya
Phone ke hilne ko tasveer se naapkar hatana: shake mein goal tak kabhi nahi pahuncha.
