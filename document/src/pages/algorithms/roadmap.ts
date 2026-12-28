import {AlgoCategory, AlgoSection, Localized} from "../../../types/global";

// 홈 카드가 쓰는 알고리즘 한 줄 소개. 페이지를 집필하면 여기에 함께 적는다.
export interface AlgoBlurb {
    slug: string;
    blurb: Localized<string>;
}

export const ALGO_BLURBS: AlgoBlurb[] = [
    {
        slug: "bfs",
        blurb: {
            en: "Search level by level with a FIFO queue to find the fewest-edge path " +
                "on any graph. The graph searches in this section build on it.",
            ko: "FIFO 큐로 가까운 노드부터 한 단계씩 넓혀 가는 탐색. 어떤 그래프에서든 " +
                "최소 edge 경로를 찾으며, 이 섹션 graph search의 출발점이다.",
        },
    },
    {
        slug: "dijkstra",
        blurb: {
            en: "Replace BFS's FIFO with a priority queue on g to get the cheapest path " +
                "instead of the fewest-edge one. Optimal for non-negative edge costs.",
            ko: "BFS의 FIFO를 g 기준 priority queue로 바꿔, 최소 edge 경로 대신 최소 비용 " +
                "경로를 찾는다. edge 비용이 음수가 아니면 최적이다.",
        },
    },
    {
        slug: "lpa_star",
        blurb: {
            en: "An incremental A* for a known map whose costs change. It keeps g/rhs values " +
                "between runs and repairs only what the change invalidated.",
            ko: "알고 있는 지도의 cost가 바뀔 때 쓰는 incremental A*. g/rhs 값을 보존해 두고 " +
                "변경이 무효화한 부분만 repair한다.",
        },
    },
    {
        slug: "dstar_lite",
        blurb: {
            en: "Planning on an unknown map: search backward from the goal, and when the " +
                "sensor finds a wall, repair only the part of the search it invalidates.",
            ko: "지도를 모르는 채로 주행하며 계획한다. goal에서 backward로 탐색해 두고, " +
                "센서가 벽을 발견하면 그 벽이 무효화한 부분만 repair한다.",
        },
    },
    {
        slug: "ara_star",
        blurb: {
            en: "Anytime A*: find a path within a factor ε of optimal first, then lower ε " +
                "and reuse the search until the path is optimal.",
            ko: "Anytime A*. 비용이 최적의 ε배 이내인 경로를 먼저 찾고, 탐색 결과를 " +
                "재사용하며 ε을 1까지 줄여 최적 경로에 이른다.",
        },
    },
    {
        slug: "ad_star",
        blurb: {
            en: "ARA* combined with D* Lite: while driving on an unknown map, produce an " +
                "ε-bounded plan first and improve it, repairing incrementally at each new wall.",
            ko: "ARA*와 D* Lite의 결합. 모르는 지도를 주행하면서 ε배 이내의 계획을 먼저 " +
                "내고 개선하며, 벽을 발견할 때마다 incremental하게 repair한다.",
        },
    },
    {
        slug: "theta_star",
        blurb: {
            en: "Any-angle planning: at every relaxation, try connecting straight to the " +
                "expanded node's parent if it is in line of sight, so grid zigzags become straight segments.",
            ko: "Any-angle planning. relaxation마다 확장 노드의 부모가 보이면 직선으로 잇는다. " +
                "grid의 지그재그가 직선 구간으로 바뀐다.",
        },
    },
    {
        slug: "lazy_theta_star",
        blurb: {
            en: "Theta* with the expensive check deferred: assume line of sight at " +
                "generation, check it once at expansion, and pick a new parent if it was blocked.",
            ko: "비싼 검사를 미룬 Theta*. 생성할 때는 line of sight가 있다고 가정하고, " +
                "확장할 때 한 번 확인해 막혀 있으면 부모를 다시 고른다.",
        },
    },
    {
        slug: "jps",
        blurb: {
            en: "Prune symmetric grid paths by scanning in straight lines to jump points. " +
                "The path stays optimal, with far fewer expansions than A*.",
            ko: "grid의 대칭 경로를 pruning한다. jump point까지 직선으로 스캔해, A*와 같은 " +
                "비용의 최적 경로를 훨씬 적은 확장으로 찾는다.",
        },
    },
    {
        slug: "visibility_astar",
        blurb: {
            en: "Use line of sight as the successor relation: every visible cell is a " +
                "neighbor at straight-line cost, and A* finds the shortest path between cell centers.",
            ko: "line of sight를 successor 관계로 쓴다. 보이는 모든 셀이 직선거리 비용의 " +
                "이웃이 되고, A*가 셀 중심을 잇는 경로 중 가장 짧은 것을 찾는다.",
        },
    },
    {
        slug: "anya",
        blurb: {
            en: "Turn only at obstacle corners: search over corner roots and row intervals " +
                "to find the shortest any-angle path in Euclidean distance.",
            ko: "장애물 모서리에서만 꺾는다. 모서리 root와 행 interval을 탐색해 유클리드 " +
                "거리로 최단인 any-angle 경로를 찾는다.",
        },
    },
    {
        slug: "hybrid_astar",
        blurb: {
            en: "Search the vehicle's pose space with constant-curvature arcs and a binned " +
                "closed set, so the path respects the minimum turn radius.",
            ko: "차량의 pose 공간을 일정 곡률 arc로 탐색하고 closed set은 bin으로 관리해, " +
                "최소 회전 반경을 지키는 경로를 찾는다.",
        },
    },
    {
        slug: "prm",
        blurb: {
            en: "Sample random points in free space, connect pairs that can see each other, " +
                "and answer start–goal queries with graph search over the roadmap.",
            ko: "free 공간에서 점을 무작위로 뽑고 서로 보이는 점끼리 이어 roadmap을 만든다. " +
                "시작–목표 query는 이 roadmap 위의 그래프 탐색으로 답한다.",
        },
    },
    {
        slug: "prm_star",
        blurb: {
            en: "PRM with a connection radius that shrinks as γ(log n/n)^(1/d). Each node " +
                "keeps Θ(log n) neighbors, and the roadmap path converges to the optimum.",
            ko: "연결 반경이 γ(log n/n)^(1/d)로 줄어드는 PRM. 노드마다 이웃을 Θ(log n)개 " +
                "유지하면서도 roadmap 경로가 최적으로 수렴한다.",
        },
    },
    {
        slug: "rrt",
        blurb: {
            en: "Grow a tree from the start, one step at a time toward random samples. " +
                "Voronoi bias favors unexplored space, and the search ends when a branch reaches the goal.",
            ko: "시작점에서 무작위 sample 쪽으로 한 스텝씩 트리를 키운다. Voronoi bias 덕분에 " +
                "탐색하지 않은 공간으로 먼저 자라고, 가지가 goal에 닿으면 끝난다.",
        },
    },
    {
        slug: "rrt_connect",
        blurb: {
            en: "Grow two trees, one from each end. EXTEND explores, CONNECT extends greedily " +
                "toward the other tree's newest node, and the search ends when the trees meet.",
            ko: "양 끝에서 트리를 하나씩 키운다. EXTEND로 탐색하고, CONNECT로 상대 트리의 최신 " +
                "노드를 향해 막힐 때까지 뻗는다. 두 트리가 만나면 끝난다.",
        },
    },
    {
        slug: "rrt_star",
        blurb: {
            en: "RRT that keeps improving its tree. Each new node picks the cheapest parent " +
                "and rewires its neighbors, so the path converges to the optimum.",
            ko: "트리를 계속 개선하는 RRT. 새 노드마다 비용이 가장 작은 부모를 고르고 이웃을 " +
                "rewire하므로 경로가 최적으로 수렴한다.",
        },
    },
    {
        slug: "informed_rrt_star",
        blurb: {
            en: "Once RRT* has a path, sample only from the ellipse of states that could still " +
                "improve it. The cost then converges with fewer samples.",
            ko: "RRT*가 경로를 하나 찾으면, 그 경로를 더 줄일 수 있는 상태가 모인 타원 안에서만 " +
                "sample을 뽑는다. 그만큼 적은 sample로 비용이 수렴한다.",
        },
    },
    {
        slug: "fast_rrt",
        blurb: {
            en: "RRT* with three additions: sample only where the tree has not reached, try a " +
                "random direction when an extension is blocked, and shorten the paths it finds.",
            ko: "RRT*에 세 가지를 더했다. 트리가 닿지 않은 곳에서만 sample을 뽑고, 확장이 막히면 " +
                "무작위 방향을 시도하고, 찾은 경로는 shortcut으로 줄인다.",
        },
    },
    {
        slug: "fmt_star",
        blurb: {
            en: "Take PRM*'s sample batch and radius and build a tree in order of cost, as " +
                "Dijkstra does. Each node lazily collision-checks one edge instead of all its neighbors.",
            ko: "PRM*처럼 sample을 한꺼번에 뽑고 같은 반경을 쓰되, Dijkstra처럼 cost 순서로 " +
                "트리를 만든다. collision checking은 이웃마다 하지 않고 고른 edge 하나에만 lazy하게 한다.",
        },
    },
    {
        slug: "bit_star",
        blurb: {
            en: "Combine Informed RRT*'s ellipse with FMT*'s batches. An edge queue ordered by " +
                "cost connects the graph lazily, and each new batch shortens the path.",
            ko: "Informed RRT*의 타원과 FMT*의 batch를 합쳤다. cost 순서의 edge 큐로 그래프를 " +
                "lazy하게 잇고, batch를 더할 때마다 경로를 줄인다.",
        },
    },
    {
        slug: "abit_star",
        blurb: {
            en: "BIT* with heuristic inflation, which finds a first solution sooner, and " +
                "truncation, which ends a batch when little improvement is left. Both factors relax toward 1.",
            ko: "BIT*에 두 계수를 더했다. heuristic을 inflate해 첫 해를 빨리 찾고, 개선 여지가 " +
                "작으면 batch를 일찍 끝낸다. 두 계수는 batch를 거치며 1로 줄어든다.",
        },
    },
    {
        slug: "ait_star",
        blurb: {
            en: "BIT* with an obstacle-aware heuristic. A lazy reverse search over the sample " +
                "graph replaces the straight-line estimate and is updated with the edges found blocked.",
            ko: "장애물을 반영하는 heuristic을 쓰는 BIT*. 직선거리 대신 sample 그래프 위의 lazy " +
                "reverse search로 추정하고, 막힌 것으로 드러난 edge를 추정에 반영한다.",
        },
    },
    {
        slug: "eit_star",
        blurb: {
            en: "AIT* with a second estimate. Besides cost-to-go it estimates effort-to-go, the " +
                "number of collision checks a path still needs, and uses it to order the search.",
            ko: "AIT*에 추정을 하나 더했다. cost-to-go와 함께 effort-to-go, 곧 남은 경로에 " +
                "필요한 collision checking 횟수를 추정해 탐색 순서를 정할 때 쓴다.",
        },
    },
    {
        slug: "fcit_star",
        blurb: {
            en: "An informed batch planner without a connection radius. It searches the fully " +
                "connected graph of samples, so two distant states can be joined by one direct edge.",
            ko: "연결 반경을 쓰지 않는 informed batch planner. 모든 sample을 서로 짝지은 fully connected " +
                "그래프를 탐색하므로, 멀리 떨어진 두 상태도 edge 하나로 잇는다.",
        },
    },
    {
        slug: "sst",
        blurb: {
            en: "RRT without a steering function. Grow the tree by propagating random controls " +
                "and keep only the cheapest node near each witness, so the active tree stays sparse.",
            ko: "steering function이 필요 없는 RRT. random control을 propagation해 트리를 키우고, " +
                "witness마다 비용이 가장 작은 노드만 남겨 active 트리를 sparse하게 유지한다.",
        },
    },
    {
        slug: "kinodynamic_rrt_star",
        blurb: {
            en: "RRT* for systems with momentum. Edges are optimal-control trajectories of a " +
                "linear system, and their cost replaces Euclidean distance as the metric.",
            ko: "관성이 있는 시스템을 위한 RRT*. 직선 edge 대신 선형 시스템의 최적 제어 trajectory를 " +
                "쓰고, 유클리드 거리 대신 그 trajectory의 비용을 metric으로 쓴다.",
        },
    },
    {
        slug: "lqr_rrt_star",
        blurb: {
            en: "RRT* with its metric and steering derived from a Linear-Quadratic Regulator. " +
                "The metric is the LQR cost-to-go, and each edge follows the LQR feedback policy.",
            ko: "거리 metric과 steering을 Linear-Quadratic Regulator에서 유도하는 RRT*. metric은 " +
                "LQR cost-to-go이고, 각 edge는 LQR feedback policy를 따라간 trajectory다.",
        },
    },
    {
        slug: "astar",
        blurb: {
            en: "Dijkstra with an admissible heuristic: ordering the frontier by g + h " +
                "finds the same optimal path while expanding far fewer nodes.",
            ko: "Dijkstra에 admissible heuristic을 더한 탐색. frontier를 g + h로 정렬하면, " +
                "같은 최적 경로를 훨씬 적은 노드 확장으로 찾는다.",
        },
    },
    {
        slug: "potential_fields",
        blurb: {
            en: "Sum an attractive force toward the goal and a repulsive force from every nearby wall, then follow " +
                "the resultant force. The method is simple, and the demo also shows it " +
                "getting trapped in a U-shaped dead end.",
            ko: "goal의 attractive force와 주변 벽의 repulsive force를 더해 그 합력을 따라간다. 방법은 " +
                "단순하지만 U자 막다른 길에 갇히는 한계가 있고, demo에서 이를 볼 수 있다.",
        },
    },
    {
        slug: "vfh",
        blurb: {
            en: "Compress the nearby obstacle field into a polar histogram, threshold it " +
                "into open valleys, and steer for the valley closest to the goal. It keeps " +
                "the density per direction instead of a single summed force.",
            ko: "주변 장애물을 polar histogram으로 나타내고, threshold로 열린 valley를 " +
                "찾아 goal 방향에 가장 가까운 valley로 조향한다. 힘을 하나로 합치지 않고 " +
                "방향별 밀도를 쓴다.",
        },
    },
    {
        slug: "dwa",
        blurb: {
            en: "Sample the (v, ω) commands reachable within one tick, roll each forward as " +
                "an arc, and score those that can still stop in time. In a dead end the " +
                "robot slows down and stalls.",
            ko: "한 tick의 가감속으로 도달할 수 있는 (v, ω) 명령을 grid로 sampling하고, 각각을 " +
                "arc로 rollout해 제때 멈출 수 있는 후보만 채점한다. 막다른 길에서는 " +
                "감속하다가 멈춘다.",
        },
    },
    {
        slug: "pure_pursuit",
        blurb: {
            en: "Draw a lookahead circle around the robot and follow a single arc to the " +
                "point where it meets the reference path. The output is one curvature, and " +
                "obstacles are not considered.",
            ko: "로봇 둘레에 lookahead 원을 그리고, 그 원이 참조 경로와 만나는 점을 arc " +
                "하나로 따라간다. 출력은 곡률 하나이고, 장애물은 고려하지 않는다.",
        },
    },
    {
        slug: "stanley",
        blurb: {
            en: "Steer on two errors at once: the heading error against the path tangent and " +
                "the lateral offset of the front axle. It was the steering law of Stanley, the " +
                "vehicle that won the 2005 DARPA Grand Challenge.",
            ko: "경로 접선과의 각도 오차와 front axle의 crosstrack 오차를 하나의 조향식으로 묶는다. " +
                "2005년 DARPA Grand Challenge에서 우승한 차량 Stanley의 조향 법칙이다.",
        },
    },
    {
        slug: "regulated_pure_pursuit",
        blurb: {
            en: "An extension of Pure Pursuit with a speed-scaled lookahead, slow-downs " +
                "for tight corners and nearby obstacles, and a stop before a predicted " +
                "collision. It is one of the controllers included in Nav2.",
            ko: "Pure Pursuit의 확장판이다. lookahead는 속도에 비례해 늘고, 급코너와 " +
                "장애물 근처에서는 감속하며, 예측 arc가 벽에 닿으면 멈춘다. Nav2에 " +
                "포함된 controller 중 하나다.",
        },
    },
];

// 중분류 — 알고리즘 계열. 페이지 eyebrow·홈 sub-heading·사이드바 sub-label이 공유한다.
export const CATEGORIES: Array<{
    key: AlgoCategory;
    title: Localized<string>;
}> = [
    {key: "search", title: {en: "Graph Search", ko: "Graph Search"}},
    {key: "sampling", title: {en: "Sampling", ko: "Sampling"}},
    {key: "local", title: {en: "Local Planning", ko: "Local Planning"}},
];

// 대분류 — 홈의 큰 섹션이자 사이드바 disclosure 단위. 파일 구조(pages/algorithms/<section>/)도
// 이 구분을 따른다.
export const SECTIONS: Array<{
    key: AlgoSection;
    title: Localized<string>;
    desc: Localized<string>;
    categories: AlgoCategory[];
}> = [
    {
        key: "global",
        title: {en: "Global Planning", ko: "Global Planning"},
        desc: {
            en: "Start-to-goal path planning over the whole map: discrete search on grids " +
                "and graphs, and sampling-based planners for continuous spaces.",
            ko: "맵 전체를 보고 시작→목표 경로를 찾는 계획: grid·그래프 위의 이산 탐색과, " +
                "연속 공간을 위한 sampling 기반 planner.",
        },
        categories: ["search", "sampling"],
    },
    {
        key: "local",
        title: {en: "Local Planning", ko: "Local Planning"},
        desc: {
            en: "Following the global path at every control cycle: reactive avoidance and " +
                "local trajectory optimization — Potential Fields, VFH, Pure Pursuit, DWA, MPC.",
            ko: "global path를 매 제어 주기마다 따라가는 계획. reactive 회피와 local trajectory 최적화를 다룬다. " +
                "Potential Fields, VFH, Pure Pursuit, DWA, MPC.",
        },
        categories: ["local"],
    },
];

export const sectionOf = (category: AlgoCategory): AlgoSection =>
    SECTIONS.find((s) => s.categories.includes(category))?.key ?? "global"
