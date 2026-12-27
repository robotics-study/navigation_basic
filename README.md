<div align="center">

# 🤖 navigation study

### 🌐 [robotics-study.github.io/navigation_basic](https://robotics-study.github.io/navigation_basic/)

문서 사이트에서 알고리즘별 유도와 증명, live demo를 볼 수 있다. (한국어/English)

**단일 로봇 navigation planning 알고리즘을 C++과 Python으로 각각 구현한 스터디**

두 언어가 같은 설계를 따르고 같은 trace 포맷으로 탐색 과정을 기록한다.<br>
(map × algorithm × language) 매트릭스로 벤치마크한다. 여러 로봇의 조율(MAPF)은<br>
자매 저장소 [MRMP](https://github.com/robotics-study/mrmp_introduction)에서 다룬다.

*Single-robot navigation planning algorithms in C++20 and Python, with step-by-step visualization,
in-browser demos, and a benchmark matrix. Multi-agent planning (MAPF) lives in the sibling MRMP repo.*

![C++20](https://img.shields.io/badge/C%2B%2B-20-blue.svg)
![Python](https://img.shields.io/badge/Python-3.11%2B-3776AB.svg)
![CMake](https://img.shields.io/badge/CMake-%E2%89%A53.20-064F8C.svg)
![Tests](https://img.shields.io/badge/tests-812%20py%20%2B%20218%20cpp-brightgreen.svg)

| A* (1968) | RRT* (2011) | Fast-RRT (2021) |
|:---:|:---:|:---:|
| ![A*](.github/assets/astar-maze01.gif) | ![RRT*](.github/assets/rrt_star-maze01.gif) | ![Fast-RRT](.github/assets/fast_rrt-maze01.gif) |

| PRM (1996) | PRM* (2011) | FMT* (2015) | BIT* (2015) |
|:---:|:---:|:---:|:---:|
| ![PRM](.github/assets/prm-maze01.gif) | ![PRM*](.github/assets/prm_star-maze01.gif) | ![FMT*](.github/assets/fmt_star-maze01.gif) | ![BIT*](.github/assets/bit_star-maze01.gif) |

*같은 미로에서 비교한 탐색 과정. 색은 시간 순서를 나타낸다 (expanded: 노랑→갈색 · tree: 하늘색 · path: 보라→빨강).*

</div>

---

## ✨ 특징

- **📐 공통 추상화**: 모든 planner는 `GlobalPlanner`나 `LocalPlanner`를 상속하고, 구체적인 맵 대신 capability 인터페이스(`DiscreteSpace`, `SamplingSpace`, `ObstacleQuery`)에 의존한다. 새 맵 타입을 추가해도 알고리즘 코드는 바뀌지 않는다.
- **🪞 언어 미러링**: C++과 Python이 설계, 파라미터, trace 이벤트를 공유하고 코드는 각 언어의 관용을 따른다. 스키마(`spec/`), 파라미터(`configs/`), 맵(`maps/`)은 양쪽이 같은 파일을 읽는다.
- **🎬 Trace 기반 시각화**: 알고리즘은 탐색 과정을 JSON Lines 이벤트로 남기고, `tools/viz/replay.py`가 두 언어의 trace를 모두 재생한다. GIF와 PNG 스냅샷으로 저장할 수 있다.
- **📊 벤치마크 매트릭스**: `tools/bench/run_matrix.py`가 (scenario × algorithm) 전 조합을 실행해 성공 여부, runtime, path cost, expanded/samples를 리포트로 정리한다. C++과 Python의 비교도 포함한다.
- **🌐 브라우저 데모**: 벽을 그리고, start/goal을 옮기고, 파라미터를 조절하면 TypeScript로 옮긴 엔진이 바로 다시 계획한다. 같은 seed에서 Python과 sample·트리가 일치하는지 parity 스크립트로 검증한다.

## 📚 문서 사이트

**[📖 robotics-study.github.io/navigation_basic](https://robotics-study.github.io/navigation_basic/)** (우상단 토글로 한국어/English 전환)

페이지마다 개념 유도, 성질(completeness·최적성·복잡도) 증명, pseudocode 해설, 데모,
C++/Python 소스, 원 논문 링크가 있다. 아래는 global planning 페이지다.

| | | |
|---|---|---|
| [BFS](https://robotics-study.github.io/navigation_basic/algo/bfs) — Moore 1959 | [Dijkstra](https://robotics-study.github.io/navigation_basic/algo/dijkstra) — Dijkstra 1959 | [A*](https://robotics-study.github.io/navigation_basic/algo/astar) — Hart et al. 1968 |
| [JPS](https://robotics-study.github.io/navigation_basic/algo/jps) — Harabor & Grastien 2011 | [Theta*](https://robotics-study.github.io/navigation_basic/algo/theta_star) — Nash et al. 2007 | [Lazy Theta*](https://robotics-study.github.io/navigation_basic/algo/lazy_theta_star) — Nash, Koenig & Tovey 2010 |
| [Visibility A*](https://robotics-study.github.io/navigation_basic/algo/visibility_astar) — cell-centre any-angle | [Anya](https://robotics-study.github.io/navigation_basic/algo/anya) — Harabor et al. 2016 | [LPA*](https://robotics-study.github.io/navigation_basic/algo/lpa_star) — Koenig & Likhachev 2001 |
| [D* Lite](https://robotics-study.github.io/navigation_basic/algo/dstar_lite) — Koenig & Likhachev 2002 | [ARA*](https://robotics-study.github.io/navigation_basic/algo/ara_star) — Likhachev, Gordon & Thrun 2003 | [AD*](https://robotics-study.github.io/navigation_basic/algo/ad_star) — Likhachev et al. 2005 |
| [Hybrid A*](https://robotics-study.github.io/navigation_basic/algo/hybrid_astar) — Dolgov et al. 2008 | [PRM](https://robotics-study.github.io/navigation_basic/algo/prm) — Kavraki et al. 1996 | [PRM*](https://robotics-study.github.io/navigation_basic/algo/prm_star) — Karaman & Frazzoli 2011 |
| [RRT](https://robotics-study.github.io/navigation_basic/algo/rrt) — LaValle 1998 | [RRT-Connect](https://robotics-study.github.io/navigation_basic/algo/rrt_connect) — Kuffner & LaValle 2000 | [RRT*](https://robotics-study.github.io/navigation_basic/algo/rrt_star) — Karaman & Frazzoli 2011 |
| [Informed RRT*](https://robotics-study.github.io/navigation_basic/algo/informed_rrt_star) — Gammell et al. 2014 | [Fast-RRT](https://robotics-study.github.io/navigation_basic/algo/fast_rrt) — Wu et al. 2021 | [FMT*](https://robotics-study.github.io/navigation_basic/algo/fmt_star) — Janson et al. 2015 |
| [BIT*](https://robotics-study.github.io/navigation_basic/algo/bit_star) — Gammell et al. 2015 | [ABIT*](https://robotics-study.github.io/navigation_basic/algo/abit_star) — Strub & Gammell 2020 | [AIT*](https://robotics-study.github.io/navigation_basic/algo/ait_star) — Strub & Gammell 2020 |
| [EIT*](https://robotics-study.github.io/navigation_basic/algo/eit_star) — Strub & Gammell 2022 | [FCIT*](https://robotics-study.github.io/navigation_basic/algo/fcit_star) — Wilson et al. 2025 | [SST](https://robotics-study.github.io/navigation_basic/algo/sst) — Li, Littlefield & Bekris 2016 |
| [Kinodynamic RRT*](https://robotics-study.github.io/navigation_basic/algo/kinodynamic_rrt_star) — Webb & van den Berg 2013 | [LQR-RRT*](https://robotics-study.github.io/navigation_basic/algo/lqr_rrt_star) — Perez et al. 2012 | |

> 사이트 소스는 `document/` (React + Vite SPA). `main` 에 push 되면 GitHub Actions 가
> 빌드해 GitHub Pages 로 배포한다 (`.github/workflows/deploy.yml`).
>
> ```bash
> cd document && yarn install && yarn dev    # 로컬 개발 서버
> yarn build                                 # 배포 번들 (prerender + sitemap 포함)
> node scripts/check-engine-parity.mjs       # 브라우저 데모 엔진 ↔ python trace parity 검증
> ```

## 🗺️ 구현 현황 (parity)

| 카테고리 | 알고리즘 | C++ | Python | 원 논문 |
|---|---|:---:|:---:|---|
| global_planning | BFS | ✅ | ✅ | Moore (1959) |
| global_planning | Dijkstra | ✅ | ✅ | Dijkstra (1959) |
| global_planning | A* | ✅ | ✅ | Hart, Nilsson & Raphael (1968) |
| global_planning | ARA* | ✅ | ✅ | Likhachev, Gordon & Thrun (2003) |
| global_planning | AD* | ✅ | ✅ | Likhachev, Ferguson, Gordon, Stentz & Thrun (2005) |
| global_planning | JPS | ✅ | ✅ | Harabor & Grastien (2011) |
| global_planning | LPA* | ✅ | ✅ | Koenig & Likhachev (2001) · Koenig, Likhachev & Furcy (2004) |
| global_planning | D* Lite | ✅ | ✅ | Koenig & Likhachev (2002) |
| global_planning | Theta* | ✅ | ✅ | Nash, Daniel, Koenig & Felner (2007) |
| global_planning | Lazy Theta* | ✅ | ✅ | Nash, Koenig & Tovey (2010) |
| global_planning | Visibility A* (cell-centre any-angle) | ✅ | ✅ | visibility-graph A* (Lozano-Pérez & Wesley 1979) |
| global_planning | Anya (optimal any-angle) | ✅ | ✅ | Harabor, Grastien, Öz & Aksakalli (2016) |
| global_planning | Hybrid A* | ✅ | ✅ | Dolgov, Thrun, Montemerlo & Diebel (2008) |
| global_planning | RRT | ✅ | ✅ | LaValle (1998) |
| global_planning | RRT-Connect | ✅ | ✅ | Kuffner & LaValle (2000) |
| global_planning | RRT* | ✅ | ✅ | Karaman & Frazzoli (2011) |
| global_planning | LQR-RRT* | ✅ | ✅ | Perez, Platt, Konidaris, Kaelbling & Lozano-Pérez (2012) |
| global_planning | Kinodynamic RRT* | ✅ | ✅ | Webb & van den Berg (2013) |
| global_planning | Informed RRT* | ✅ | ✅ | Gammell et al. (2014) |
| global_planning | PRM | ✅ | ✅ | Kavraki et al. (1996) |
| global_planning | PRM* | ✅ | ✅ | Karaman & Frazzoli (2011) |
| global_planning | FMT* | ✅ | ✅ | Janson et al. (2015) |
| global_planning | BIT* | ✅ | ✅ | Gammell et al. (2015) |
| global_planning | ABIT* | ✅ | ✅ | Strub & Gammell (2020) |
| global_planning | SST | ✅ | ✅ | Li, Littlefield & Bekris (2016) |
| global_planning | AIT* | ✅ | ✅ | Strub & Gammell (2020/2022) |
| global_planning | EIT* | ✅ | ✅ | Strub & Gammell (2022) |
| global_planning | FCIT* | ✅ | ✅ | Wilson, Thomason, Kingston, Kavraki & Gammell (2025) |
| global_planning | Fast-RRT | ✅ | ✅ | Wu et al. (2021) |
| local_planning | Potential Fields | ✅ | ✅ | Khatib (1986) |
| local_planning | VFH | ✅ | ✅ | Borenstein & Koren (1991) |
| local_planning | DWA | ✅ | ✅ | Fox, Burgard & Thrun (1997) |
| local_planning | VO | ✅ | ✅ | Fiorini & Shiller (1998) |
| local_planning | RVO | ✅ | ✅ | van den Berg, Lin & Manocha (2008) |
| local_planning | ORCA | ✅ | ✅ | van den Berg, Guy, Lin & Manocha (2011) |
| local_planning | Pure Pursuit | ✅ | ✅ | Coulter (1992) |
| local_planning | Stanley | ✅ | ✅ | Thrun et al. (2006) |
| local_planning | Regulated Pure Pursuit | ✅ | ✅ | Macenski, Singh, Martin & Gines (2023) |
| local_planning | Elastic Bands | ✅ | ✅ | Quinlan & Khatib (1993) |
| local_planning | TEB | ✅ | ✅ | Rösmann et al. (2012/2017) |
| local_planning | MPC | ✅ | ✅ | Klančar & Škrjanc (2007) |
| local_planning | MPPI | ✅ | ✅ | Williams et al. (2016/2018) |

전체 서지는 각 알고리즘 페이지의 References 절에 있다.

## 🚀 빠른 시작

```bash
# Python (>= 3.11): navigation 패키지 + viz/dev extras
cd python && pip install -e ".[dev,viz]" && cd ..
pytest python/tests            # 812 passed, 110 skipped

# C++ (C++20, CMake >= 3.20, GoogleTest 는 FetchContent 자동)
cmake -S cpp -B cpp/build -DCMAKE_BUILD_TYPE=Release
cmake --build cpp/build -j
ctest --test-dir cpp/build     # 218 tests
```

### 데모 실행 (두 언어의 CLI 인자가 같다)

```bash
# Python
python python/demos/demo_astar.py \
  --map maps/grid/maze01.yaml --scenario maps/scenarios/maze01_s1.yaml \
  --params configs/global_planning/astar.yaml --trace out/astar.jsonl

# C++ (동일 인자)
./cpp/build/demos/demo_astar \
  --map maps/grid/maze01.yaml --scenario maps/scenarios/maze01_s1.yaml \
  --params configs/global_planning/astar.yaml --trace out/astar.jsonl
```

stdout 에 한 줄 JSON metric, `--trace` 경로에 step-by-step JSONL trace 가 남는다.
옵션: `[--seed N] [--connectivity 4|8]`

### 시각화 (C++/Python trace 공용)

```bash
python tools/viz/replay.py out/astar.jsonl                    # interactive 재생
python tools/viz/replay.py out/astar.jsonl --gif out/astar.gif --snapshots out/snaps/
```

### 벤치마크

```bash
python tools/bench/run_matrix.py --out out/report.md
```

실측 요약 (maze01, seed 1):

| algorithm | path cost | 탐색량 | 특성 |
|---|---|---|---|
| BFS | 28.73 | 221 expanded | edge 수 최소 |
| Dijkstra | 28.73 | 211 expanded | 비용 최적 |
| A* | 28.73 | **108 expanded** | 비용 최적 + heuristic |
| RRT | 18.41 | 229 samples | 첫 feasible 해 |
| RRT* | **13.46** | 8,000 samples | anytime 최적 수렴 |
| Fast-RRT | 13.47 | 8,000 samples | + shortcut (waypoint 5개) |

## 📁 저장소 구조

```
├── spec/          # 언어 공용 계약 — trace/param 스키마, 맵 포맷 (single source of truth)
├── maps/          # 벤치마크 맵 (grid/graph/topology/continuous) + start/goal 시나리오
├── configs/       # 알고리즘별 파라미터 yaml — C++/Python 이 같은 파일을 읽는다
├── cpp/           # C++20 구현 (include + src + demos + GoogleTest)
├── python/        # Python 구현 (navigation 패키지 + demos + pytest)
├── tools/         # viz(trace 재생기) · bench(매트릭스 러너) · web_export(사이트용 trace)
└── document/      # 문서 사이트 (React + Vite SPA → GitHub Pages)
```

아키텍처 원칙(의존 방향, capability 모델, trace 계약)은 [CLAUDE.md](CLAUDE.md) 참고.

## 🧭 새 알고리즘 추가

1. `configs/<category>/<algo>.yaml` 파라미터 선언 → 2. 두 언어 구현 (`required_capabilities()` 포함)
→ 3. trace 이벤트 방출 → 4. 두 언어 demo → 5. 단위 테스트 (최적성/no-path/param 검증)
→ 6. bench 매트릭스 통과 → 7. `replay.py --gif/--snapshots` 렌더 확인 → 8. parity 표 + 문서 사이트 페이지 갱신.

상세 체크리스트는 [CLAUDE.md](CLAUDE.md) 참고.

## 📄 라이선스

문서 사이트 데모의 Husky 모델(`document/public/robots/husky.bin`)은 Clearpath Robotics의 것으로, [BSD-3-Clause](third_party/clearpath_husky/LICENSE) 조건으로 쓴다.
