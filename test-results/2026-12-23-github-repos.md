# GitHub ke repos: kya kaam ka hai, kya nahi (2026-12-23)

User ne ChatGPT se research karwayi thi. Har repo ka licence, umar aur code khud dekha (GitHub API aur source se).
Jo aazmaya nahi gaya, uske aage "nahi aazmaya" likha hai.

| Repo | Licence | Haal | Hamare liye |
|---|---|---|---|
| [kornia-slam](https://github.com/kornia/kornia-slam) | Apache-2.0 | Rust, aaj bhi commit aaye, v0.1 "early release" | Loop closure ke liye sabse achha ummeedwar. **Aazmaya, abhi nahi liya** (neeche) |
| [apex-solver](https://github.com/amin-abouee/apex-solver) | Apache-2.0 | Rust, zinda | Kornia ka apna solver hai (`faer`). Apna loop closure likhein to kaam ka |
| [OpenBot](https://github.com/ob-f/OpenBot) | MIT | 2020 se, 3,978 stars | Neeche dekho |
| [iRotate](https://github.com/eliabntt/irotate_active_slam) | **GPL-3.0** | 2023 se band, ROS1 | Code **nahi** le sakte (hamara Apache-2.0). Idea liya: wahan dekho jahan se raasta khulta hai |
| [navigation2](https://github.com/ros-navigation/navigation2) | Apache/BSD/LGPL mila-jula | Zinda, ROS2 | Spin, backup, wait: teeno ka kaam hamare `LookAround`, `BackingOff`, `HoldStill` pehle se karte hain |
| [m-explore-ros2](https://github.com/robo-friends/m-explore-ros2) | BSD | Zinda, ROS2 | Frontier exploration. Apne-aap ghar ka naksha banane ke waqt dekhna |
| [VINS-Mobile](https://github.com/HKUST-Aerial-Robotics/VINS-Mobile) | **GPL-3.0** | 2019 se band, iOS | Code nahi le sakte, purana bhi hai |
| [IndoorObstacleDiscovery-RG](https://github.com/xuefeng-cvr/IndoorObstacleDiscovery-RG) | **koi licence nahi** | MATLAB | Code nahi le sakte. Chamakte farsh wala idea baad ke liye |
| [ros2-copilot-skills](https://github.com/wimblerobotics/ros2-copilot-skills) | Apache-2.0 | April 2026 | Nav2 ki settings samjhata hai (`spin_dist`, YAML). Hamare yahan ROS nahi, install nahi kiya |

## OpenBot aur AndroPi mein farq

OpenBot 2020 ka hai aur achha project hai. Raasta alag hai:

| | OpenBot (jo code mein dikha) | AndroPi |
|---|---|---|
| Goal tak jaana | Google ARCore se jagah + ek neural network (`navigation.tflite`) jo seedha motor ki speed deta hai | Apna camera odometry, apna naksha, apna planner |
| Naksha aur planner | Us navigation code mein nahi mila | Hai: 0.1 m cells, A*, band raaste yaad |
| Rust | Nahi | Vision, planner, naksha |
| Bina robot ke jaanch | Nahi jaancha | Three.js simulator, 11 kamre |
| Milti baat | Tracking khote hi ya 0-update par rukna, stop dobara bhejna | Yahi, aur aage: Arbiter + safety gate |

Kaun behtar chalta hai, ye **nahi naapa**: dono ko ek jagah chalaya nahi.

## Kornia SLAM ka prayog

**Nateeja:** ek camera ke saath, jaisa abhi hai, hamare kaam ka **nahi**. App mein kuch nahi joda.

**Kaise:** simulator ke band kamre (`pocket`) ki ek recorded drive, 521 tasveerein (640×480), PC par, Kornia `0fcf327` ki default ek-camera setting. Do baar chalaya, dono baar lagbhag wahi.

| Naap | Kornia SLAM |
|---|---|
| Tasveerein jinme jagah mili | 205/521 (316 chhodi) |
| Lambai ka paimana, alag tukdon mein | 0.6 se 4.8 guna (sahi hota to ek jaisa rehta) |
| Sabse achhe ek paimane ke baad galti (RMSE) | 0.36 m |
| Waqt prati tasveer, PC | beech ka 11–17 ms, 95 % 241–305 ms ke andar |

Tulna ke liye: hamari apni camera odometry Redmi par isi kamre ki do doosri drives ke ant mein 0.03 aur 0.07 m galat thi. **Ye wahi drive nahi hai**, isliye seedhi barabari nahi.

**Kyon:** ek camera se asli lambai pata nahi chalti; hamari odometry farsh aur camera ki oonchai se naapti hai. Jagah par ghoomne aur saadi deewar par wo raasta kho deta hai, phir naye paimane se shuru karta hai.

**Kya nahi hua:** sirf ek drive, sabse mushkil kamra. Doosri settings, do camera, IMU aur Redmi nahi aazmaye. Uska loop closure ek camera par chalta hi nahi, aur ORB-SLAM3 ki GPL vocabulary maangta hai.

**Aage:** loop closure apni odometry ke upar khud likhein (jagah pehchano, phir `apex-solver` se naksha seedha karo).
