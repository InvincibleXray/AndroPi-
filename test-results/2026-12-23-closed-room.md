# Band jagah: robot poora ghoomta nahi (2026-12-23)

**Nateeja:** `pocket` kamre se robot kabhi nahi nikla. Wo poora ghoomkar dekhta hi nahi. **Abhi theek nahi hua**, agla kaam yahi hai.

> Phone/PC par app asli thi, robot aur kamra nakli (simulator). **Asli robot ka saboot nahi hai.**

**Kaise:** `pocket` ki recorded drives se nikala ki robot ne kis-kis disha mein munh kiya. Kamra U jaisa hai, nikalne ka raasta peeche se.

| Naap | Nateeja |
|---|---|
| 360° mein se kitna dekha (zyadatar drives) | 110–170° |
| Saadi deewar ke saamne jam | 45 s tak |
| Goal pahuncha | 0 |

## Wajah
1. Robot sirf paanch disha dekhta hai (0, ±60, ±110°), aur 25° pehle hi "dekh liya" maan leta hai. Peeche ka hissa kabhi nahi dikhta.
2. Saadi deewar par camera ko nishaan nahi milte ("Scene geometry untrusted"), aur tab safety gate **mudna bhi** rok deta hai.

## Aage kya aazmayenge
Thoda peeche, phir poora 360°, har ~30° par rukkar dekhna. Saadi deewar ke saamne gyro ke bharose mudna, sirf jab kono ko jagah ho. Yahi soch [Nav2](https://docs.nav2.org/behavior_trees/overview/detailed_behavior_tree_walkthrough.html) mein bhi hai: ghoomo, ruko, peeche hato.
