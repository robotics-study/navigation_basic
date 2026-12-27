import {ReactNode} from "react";
import {T, useTr} from "../../libs/i18n";
import {InlineMath} from "../../components/math/Tex";
import DiscretizeVsSample from "../../components/panels/intro/DiscretizeVsSample";
import SearchVsSampleLive from "../../components/panels/intro/SearchVsSampleLive";

// navigation stack 파이프라인 다이어그램 — 외부 자산 없이 토큰 색만으로 그린다.
const StackBox = ({label, sub, accent}: {label: string; sub: string; accent?: boolean}) => (
    <div className={`flex-1 min-w-[120px] rounded-xl border px-3 py-2 text-center ${
        accent ? "border-[var(--accent)] bg-[color-mix(in_srgb,var(--accent)_10%,transparent)]" : "border-border bg-surface"}`}>
        <div className="font-semibold text-sm">{label}</div>
        <div className="text-xs text-muted">{sub}</div>
    </div>
)

const Arrow = ({label}: {label: string}) => (
    <div className="flex flex-col items-center justify-center px-1 text-muted">
        <span className="text-xs">{label}</span>
        <span aria-hidden="true">→</span>
    </div>
)

const StackDiagram = ({children}: {children?: ReactNode}) => {
    const t = useTr()
    return (
        <div className="my-5">
            <div className="flex flex-wrap items-stretch gap-1.5">
                <StackBox label={t("Map + Goal", "Map + Goal")} sub={t("known world", "알려진 지도")}/>
                <Arrow label="plan"/>
                <StackBox label="Global Planner" sub={t("this section", "이 섹션")} accent/>
                <Arrow label="path"/>
                <StackBox label="Local Planner" sub={t("follow + avoid", "추종 + 회피")}/>
                <Arrow label="cmd"/>
                <StackBox label={t("Robot", "로봇")} sub={t("sensors feed back", "센서 feedback")}/>
            </div>
            {children}
        </div>
    )
}

const GlobalPlanning = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    Global planning finds a route from the start to the goal on a given map. Path
                    tracking, obstacle avoidance, and multi-robot coordination usually assume that
                    such a route already exists. This section covers the algorithms that produce it.
                </p>}
                ko={<p>
                    Global planning은 주어진 지도에서 시작점부터 목표까지 가는 경로를 찾는 일이다.
                    경로 추종, 장애물 회피, 다중 로봇 조율은 대개 이 경로가 이미 있다고 보고
                    동작한다. 이 섹션에서는 그 경로를 만드는 알고리즘을 다룬다.
                </p>}
            />

            <h2>{t("The Problem", "문제 정의")}</h2>
            <T
                en={<>
                    <p>
                        Given a map of the environment, a start
                        state <InlineMath math="s"/>, and a goal state <InlineMath math="g"/>, find a
                        collision-free path from <InlineMath math="s"/> to <InlineMath math="g"/>.
                        The path should minimize a cost such as length if possible, and a guarantee of
                        optimality or bounded suboptimality is desirable. Three assumptions
                        distinguish this problem from the later parts of the stack:
                    </p>
                    <ul>
                        <li>The map is <strong>known in advance</strong> as an occupancy grid, a graph,
                            or a list of geometric obstacles. D* Lite and AD* are exceptions: they start
                            without a map.</li>
                        <li>Planning happens <strong>before moving</strong>, so it can take
                            milliseconds to seconds.</li>
                        <li>The robot is simplified, usually to a point or a disk. Kinematics and
                            dynamics are mostly left to other stages. Hybrid A* and the kinodynamic
                            planners are exceptions.</li>
                    </ul>
                </>}
                ko={<>
                    <p>
                        환경 지도와 시작 상태 <InlineMath math="s"/>, 목표 상태{" "}
                        <InlineMath math="g"/>가 주어졌을 때, <InlineMath math="s"/>에서{" "}
                        <InlineMath math="g"/>로 가는 충돌 없는 경로를 찾는다. 가능하면 길이 같은
                        비용을 최소화하고, 최적성이나 suboptimality bound를 보장하면 더 좋다. 스택의
                        뒷단과 구분되는 가정이 세 가지 있다:
                    </p>
                    <ul>
                        <li>지도를 <strong>미리 알고 있다</strong>. 지도는 occupancy grid, graph, 기하
                            장애물 리스트 등으로 주어진다. 지도 없이 출발하는 D* Lite와 AD*는
                            예외다.</li>
                        <li><strong>움직이기 전에</strong> 계획한다. 그래서 밀리초에서 초 단위의
                            시간을 쓸 수 있다.</li>
                        <li>로봇을 단순화한다. 보통 점이나 원판으로 취급하고, kinematics와 dynamics는 대개
                            다른 단계에서 다룬다. Hybrid A*와 kinodynamic 계열은 예외다.</li>
                    </ul>
                </>}
            />

            <h2>{t("Where It Sits in the Navigation Stack", "Navigation Stack에서의 위치")}</h2>
            <StackDiagram/>
            <T
                en={<p>
                    The global planner takes the map and produces a path. The local planner takes
                    that path and produces velocity commands, reacting to obstacles that are not on
                    the map. The global planner runs rarely, so it can take its time and consider the
                    whole map. The local planner runs every control cycle, so it has to be fast and
                    looks only at the robot's surroundings. When the environment changes and the path
                    is no longer valid, the global planner replans. Incremental algorithms (LPA*, D*
                    Lite, AD*) reduce the cost of that replanning.
                </p>}
                ko={<p>
                    Global planner는 지도를 받아 경로를 만든다. local planner는 그 경로를 받아 속도
                    명령을 만들고, 지도에 없던 장애물에 반응한다. global planner는 가끔 실행되므로
                    시간을 들여 지도 전체를 살펴도 된다. local planner는 매 제어 주기마다 실행되므로
                    빨라야 하고, 로봇 주변만 본다. 환경이 변해 경로를 쓸 수 없게 되면 global
                    planner가 다시 계획한다. incremental 계열(LPA*, D* Lite, AD*)은 이 replanning의
                    비용을 줄이는 알고리즘이다.
                </p>}
            />

            <h2>{t("Two Families: Search and Sampling", "두 계열: Search와 Sampling")}</h2>
            <T
                en={<>
                    <p>
                        The space of positions is continuous, so it cannot be enumerated. The two
                        families in this section handle this in different ways:
                    </p>
                    <ul>
                        <li>
                            <strong>Graph search</strong> discretizes the space first, as a grid or a
                            graph, and then searches it systematically. It is complete, and can be
                            optimal, on that graph. The quality of the answer depends on the resolution,
                            and the size of a grid grows exponentially with the dimension.
                        </li>
                        <li>
                            <strong>Sampling</strong> keeps the space continuous, draws random samples
                            from it, and connects them into trees (RRT family) or roadmaps (PRM
                            family). The guarantees weaken to <em>probabilistic</em> completeness and{" "}
                            <em>asymptotic</em> optimality, but the approach extends to high-dimensional
                            spaces and complex constraints that grids cannot handle.
                        </li>
                    </ul>
                </>}
                ko={<>
                    <p>
                        위치 공간은 연속이라 모든 위치를 하나씩 살펴볼 수 없다. 이 섹션의 두 계열은 이
                        문제를 서로 다르게 다룬다:
                    </p>
                    <ul>
                        <li>
                            <strong>Graph search</strong>는 공간을 먼저 grid나 그래프로 이산화한 뒤
                            체계적으로 탐색한다. 그 그래프 위에서는 complete하고, 최적성도 보장할 수
                            있다. 대신 답의 품질이 해상도에 좌우되고, grid의 크기는 차원에 따라
                            지수적으로 커진다.
                        </li>
                        <li>
                            <strong>Sampling</strong>은 공간을 연속인 채로 두고 무작위 sample을 뽑아
                            트리(RRT 계열)나 roadmap(PRM 계열)으로 잇는다. 보장은{" "}
                            <em>probabilistic</em> completeness와 <em>asymptotic</em> optimality로 약해지지만, grid로는
                            감당할 수 없는 고차원 공간과 복잡한 제약에도 쓸 수 있다.
                        </li>
                    </ul>
                </>}
            />
            <DiscretizeVsSample/>
            <table>
                <thead>
                <tr>
                    <th></th>
                    <th>Graph Search</th>
                    <th>Sampling</th>
                </tr>
                </thead>
                <tbody>
                <tr>
                    <td>{t("space", "공간")}</td>
                    <td>{t("discretized (grid/graph)", "이산화 (grid/graph)")}</td>
                    <td>{t("continuous", "연속")}</td>
                </tr>
                <tr>
                    <td>{t("completeness", "completeness")}</td>
                    <td>{t("complete (on the graph)", "complete (그래프 위에서)")}</td>
                    <td>{t("probabilistically complete", "probabilistically complete")}</td>
                </tr>
                <tr>
                    <td>{t("optimality", "최적성")}</td>
                    <td>{t("optimal (A*, admissible h)", "최적 (A*, admissible h)")}</td>
                    <td>{t("asymptotically optimal (RRT*, BIT*)", "asymptotically optimal (RRT*, BIT*)")}</td>
                </tr>
                <tr>
                    <td>{t("hard cases", "어려운 경우")}</td>
                    <td>{t("large maps, high dimensions", "큰 맵, 높은 차원")}</td>
                    <td>{t("narrow passages", "좁은 통로")}</td>
                </tr>
                <tr>
                    <td>{t("representative", "대표 알고리즘")}</td>
                    <td>Dijkstra, A*, D* Lite, Theta*, JPS</td>
                    <td>RRT, RRT*, PRM, Informed RRT*, BIT*</td>
                </tr>
                </tbody>
            </table>

            <T
                en={<p>
                    The demo below gives A* and RRT* the same map, start, and goal. A* expands cells
                    outward from the start in order of estimated cost and returns the optimal path on
                    the grid. RRT* does not use a grid. It grows a tree through random samples and
                    keeps improving the path after a branch first reaches the goal. Compare which
                    parts of the space each one explores.
                </p>}
                ko={<p>
                    아래 demo에서는 A*와 RRT*가 같은 맵에서 같은 시작점과 목표로 경로를 찾는다. A*는
                    시작점에서부터 추정 비용이 작은 순서로 셀을 확장하고, grid 위의 최적 경로를
                    찾는다. RRT*는 grid를 쓰지 않는다. 무작위 sample로 트리를 키우고, 가지가 목표에
                    닿은 뒤에도 경로를 계속 개선한다. 각각 공간의 어느 부분을 탐색하는지 비교할 수 있다.
                </p>}
            />
            <SearchVsSampleLive/>

            <h2>{t("Suggested Reading Order", "권장 읽기 순서")}</h2>
            <T
                en={<>
                    <p>
                        Later pages assume the earlier ones, and the sidebar follows the same order.
                    </p>
                    <p>
                        In graph search, <strong>BFS → Dijkstra → A*</strong> introduces costs and
                        heuristics. <strong>JPS</strong> uses grid symmetry to go faster. The any-angle
                        methods (<strong>Theta* → Lazy Theta* → Visibility A* → Anya</strong>) remove
                        the 45° turns that a grid imposes. The incremental and anytime variants
                        (<strong>LPA* → D* Lite → ARA* → AD*</strong>) handle changing maps and limited
                        planning time. <strong>Hybrid A*</strong> adds vehicle kinematics.
                    </p>
                    <p>
                        In sampling, <strong>PRM → PRM*</strong> builds roadmaps and <strong>RRT →
                        RRT-Connect</strong> grows trees. <strong>RRT* → Informed RRT* →
                        Fast-RRT</strong> improves path quality and convergence. The batch family
                        (<strong>FMT* → BIT* → ABIT* → AIT* → EIT* → FCIT*</strong>) processes samples
                        in batches and orders the search over them. The kinodynamic planners
                        (<strong>SST → Kinodynamic RRT* → LQR-RRT*</strong>) take the robot's dynamics
                        into account.
                    </p>
                </>}
                ko={<>
                    <p>
                        뒤 페이지는 앞 페이지의 내용을 전제로 하고, 사이드바도 같은 순서다.
                    </p>
                    <p>
                        graph search에서는 <strong>BFS → Dijkstra → A*</strong>로 비용과 heuristic을
                        익힌다. <strong>JPS</strong>는 grid의 대칭성을 이용해 속도를 높인다. any-angle
                        계열(<strong>Theta* → Lazy Theta* → Visibility A* → Anya</strong>)은 grid
                        때문에 생기는 45° 꺾임을 없앤다. incremental·anytime 계열(<strong>LPA* → D*
                        Lite → ARA* → AD*</strong>)은 지도가 바뀌거나 계획 시간이 부족한 상황을
                        다룬다. <strong>Hybrid A*</strong>는 차량 kinematics를 더한다.
                    </p>
                    <p>
                        sampling에서는 <strong>PRM → PRM*</strong>가 roadmap을 만들고, <strong>RRT →
                        RRT-Connect</strong>가 트리를 키운다. <strong>RRT* → Informed RRT* →
                        Fast-RRT</strong>는 경로 품질과 수렴 속도를 개선한다. batch
                        계열(<strong>FMT* → BIT* → ABIT* → AIT* → EIT* → FCIT*</strong>)은 sample을
                        묶음으로 뽑아 놓고 탐색 순서를 정한다. kinodynamic 계열(<strong>SST →
                        Kinodynamic RRT* → LQR-RRT*</strong>)은 로봇의 dynamics를 고려한다.
                    </p>
                </>}
            />
        </>
    )
}

export default GlobalPlanning
