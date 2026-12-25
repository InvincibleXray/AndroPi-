# Baaki dimaag Rust mein + modh theek (2026-12-25)

**Nateeja:** Rust wala dimaag chalta hai aur Kotlin jaisa hi jawab deta hai. Drives mein ek badi purani kami mili (robot modh par lagbhag seedha chalta tha) aur theek hui. Tang kamron mein BO motor: **10/12 → 14/14**, 48.6 → 36.3 s, 0 takkar.

Sab simulator mein, sirf camera se. Asli robot par kuch nahi chala (robot nahi hai). Physical gate koi pass nahi.

## Number: pehle → baad

"Pehle" = isi branch ka Rust, bina driving ke sudhaar. BO motor, `twoboxes`, `pillars`, `clutter`, `chairs`.

| Kya | Pehle | Baad |
|---|---|---|
| Pahuncha | 10/12 | 14/14 |
| Ausat waqt | 48.6 s | 36.3 s |
| Ek drive mein rukna | 20.6 baar | 9.6 baar |
| Takkar | 0 | 0 |
| Cheez se doori, beech ka number | 5.5 cm | 5 cm |
| Cheez se doori, sabse kam | 2 cm | **1 cm** (`clutter`) |
| Halka modh: 0.35 rad/s maanga | purani recordings: 0.86 maanga, 0.08 muda | 0.35 muda (BO), 0.38 (normal) |
| Bada ghar | 9/10 stop (3 version, 4 baar) | 10/10 (ek baar) |
| `pocket`, BO motor | nahi naapa | aakhri do version: 5/5 (36–73 s) |

- "Baad" wale 14 mein do version hain; unke beech ka badlav (aakhir mein hata diya) in drives mein ek baar bhi kaam nahi aaya.
- Normal motor: 11/11 kamre, 0 takkar, 10–36 s.
- BO ke khule kamre (`living`, `open`, `door`, `corridor`, `gap`, `corner`): sab pahunche, 19–45 s.

## Kya dikkat thi, kya kiya

| # | Dikkat | Ab |
|---|---|---|
| 1 | Firmware kam taakat ko 45 tak utha deta hai, isliye dheeme modh mein dono pahiye barabar ghoomte the | `CurveKeeper`: bahar wale pahiye ko zyada, aur gyro dekh kar kami poori |
| 2 | 25°/s se tez modh par camera ko raasta nahi dikhta, robot rukta tha | Chalte hue modh 20°/s tak |
| 3 | Jo modh gate rok dega wahi bhejta tha | Pehle jagah par mudta hai |
| 4 | Gate ne roka hua waqt bhi "aage khisakne" ke waqt mein ginta tha, phir hamesha khada | Roka hua waqt nahi ginta |
| 5 | Peeche hat kar bina mude wapas wahin aata tha | Jagah banne par mudta hai |
| 6 | 7 cm aage-peeche (camera ne naapa) ko "atak gaya" maan kar goal hata deta tha | Naapi hui chaal ginta hai |
| 7 | 1.8 m door goal ke liye 18 m ghar ka chakkar | Pehle seedha; 15 s mein paas na aaye to lamba raasta |
| 8 | Rust gate ka ek der wala jawab use poori drive ke liye band karta tha | 5 der wale jawab ke baad |

## Aazmaya aur hataya
- Ek pahiya rok kar modh: modh sahi, par 50°/s ke jhatke se rukna dugna.
- Jagah na ho to lambi taraf se ghoomna: test mein 28 s, bina uske 11 s.
- Planner mein "chhota raasta pehle": asar nahi hua, asli jagah `FarWay` thi.

## Rust ki jaanch
- Rust test 75/75, app test 902/902, 0 chhoda.
- 45 recorded drives: 51,096 raaste, Rust = Kotlin, 0 farq.
- Simulator ki har drive mein safety gate: 0 farq, 0 der, 0 mana.

## Redmi Note 7 Pro (`andropi-sim-18`, simulator se juda)
- Phone ne khud jaancha: safety gate 4800 hukm par Rust = Kotlin. Vision: kone dhoondhna 57.9 → 5.6 ms.
- BO motor, `pillars`: 1.5 m goal khambhe ko ghoom kar pahuncha, Return home 18 s, 0 takkar. Chalte hue E-STOP: ruka, goal hata.
- Ek hi drive. Lambi drive, garmi aur battery nahi naapi. Rust ke der wale jawab kitne the, wo app dikhati nahi: **nahi naapa**.

## Kya baaki
- Cheez se 1–4 cm tak ki doori: dabbe ka door wala kinara camera ko nahi dikhta.
- `chairs` beech ke version mein ek baar kone mein fansa (sapaat deewar, camera ko nishaan nahi mile). Aakhri mein nahi dikha, par drives kam hain.
- Bahut halka modh (0.1 rad/s) maange se lagbhag dugna mudta hai; naapa, chhoda.
- `pocket` BO ke pehle wale version mein ek baar 150 s mein bhi nahi nikla; baad ke 5 mein nikla.

Dobara chalane ke liye: `tools/bench/` (`build.sh`, `test.sh`, `bench.sh`, `curve.py`).
