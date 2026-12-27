import {T, useTr} from "../../libs/i18n";
import {InlineMath} from "../../components/math/Tex";
import SampleTreeVsRoadmapLive from "../../components/panels/intro/SampleTreeVsRoadmapLive";

const Sampling = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    Sampling-based planning does not try to cover the whole space. It draws random states,
                    keeps the ones that are collision-free, and connects them until the start and the goal
                    are in the same connected structure. The idea is simple, and it works well in practice.
                </p>}
                ko={<p>
                    Sampling 기반 planning은 공간 전체를 덮으려 하지 않는다. 무작위 상태를 뽑아 충돌이 없는
                    것만 남기고, 시작과 목표가 같은 연결 구조에 들어올 때까지 이어 붙인다. 발상은 단순하지만
                    실제로 잘 동작한다.
                </p>}
            />

            <h2>{t("Why Sample", "왜 sampling인가")}</h2>
            <T
                en={<p>
                    Grids do not scale with dimension. A 2D grid at a sensible resolution has thousands of
                    cells, but at 100 steps per joint a 7-DOF arm needs <InlineMath math="10^{14}"/>.
                    Building the grid also means collision-checking every cell, and the search never
                    touches most of them. Sampling does not enumerate the space. It only collision-checks
                    the states it draws and the short motions between them, so the cost depends on how many
                    samples the problem needs rather than on the number of cells.
                </p>}
                ko={<p>
                    grid는 차원이 늘면 감당하기 어렵다. 적당한 해상도의 2D grid는 수천 셀이지만, 7-DOF 팔은
                    관절마다 100칸만 나눠도 <InlineMath math="10^{14}"/>개가 된다. grid를 만들려면 모든 셀의
                    충돌을 검사해야 하는데, 그 대부분은 탐색이 쓰지 않는다. sampling은 공간을 열거하지 않는다.
                    뽑은 상태와 그 사이의 짧은 이동만 collision checking한다. 그래서 비용은 셀 수가 아니라 문제를 푸는 데
                    필요한 sample 수에 따라 정해진다.
                </p>}
            />

            <h2>{t("The Building Blocks", "구성 요소")}</h2>
            <T
                en={<>
                    <p>
                        The planners in this category are built from five primitives:
                    </p>
                    <ul>
                        <li><code>sample()</code> — draw a random state.</li>
                        <li><code>is_state_valid(s)</code> — is this state collision-free?</li>
                        <li><code>is_motion_valid(a, b)</code> — is the straight motion between two
                            states collision-free?</li>
                        <li><code>distance(a, b)</code> — how far apart are two states?</li>
                        <li><code>steer(a, b, η)</code> — move from <InlineMath math="a"/> toward{" "}
                            <InlineMath math="b"/>, at most <InlineMath math="\eta"/> far.</li>
                    </ul>
                    <p>
                        The planner does not depend on the space behind these primitives. The same RRT* code
                        plans for a point robot in 2D and, in principle, for an arm in 7D.
                    </p>
                </>}
                ko={<>
                    <p>
                        이 카테고리의 planner는 다음 다섯 가지 primitive로 만든다:
                    </p>
                    <ul>
                        <li><code>sample()</code>: 무작위 상태를 뽑는다.</li>
                        <li><code>is_state_valid(s)</code>: 이 상태는 충돌이 없는가?</li>
                        <li><code>is_motion_valid(a, b)</code>: 두 상태 사이의 직선 이동은 충돌이
                            없는가?</li>
                        <li><code>distance(a, b)</code>: 두 상태는 얼마나 떨어져 있는가?</li>
                        <li><code>steer(a, b, η)</code>: <InlineMath math="a"/>에서{" "}
                            <InlineMath math="b"/> 쪽으로 최대 <InlineMath math="\eta"/>만큼
                            움직인다.</li>
                    </ul>
                    <p>
                        공간이 바뀌어도 planner 코드는 바뀌지 않는다. 같은 RRT* 코드로 2D 점 로봇의 경로를
                        계획할 수 있고, 원리적으로는 7D 팔의 경로도 계획할 수 있다.
                    </p>
                </>}
            />

            <h2>{t("Trees and Roadmaps", "Tree와 Roadmap")}</h2>
            <T
                en={<ul>
                    <li>
                        <strong>Trees (RRT family)</strong> grow from the start: sample, find the
                        nearest tree node, steer toward the sample, add the edge if valid. The tree
                        naturally spreads into unexplored space (the Voronoi bias). It suits single-query
                        planning and extends to systems with dynamics.
                    </li>
                    <li>
                        <strong>Roadmaps (PRM family)</strong> sample the whole space up front,
                        connect neighbors into a graph, then answer queries with graph search. The
                        construction cost is spread over many queries, which suits a robot that keeps
                        working in one environment.
                    </li>
                </ul>}
                ko={<ul>
                    <li>
                        <strong>Tree (RRT 계열)</strong>는 시작점에서 자란다. sample을 뽑고, 가장
                        가까운 트리 노드를 찾고, sample 쪽으로 steer하고, 유효하면 edge를 더한다.
                        트리는 자연스럽게 아직 탐색하지 않은 공간으로 퍼진다(Voronoi bias). 단일 query에 적합하고,
                        dynamics가 있는 시스템으로도 확장된다.
                    </li>
                    <li>
                        <strong>Roadmap (PRM 계열)</strong>은 공간 전체를 미리 sampling해 이웃을
                        그래프로 잇고, query는 graph search로 답한다. 구축 비용을 여러 query가 나눠 가지므로,
                        한 환경에서 계속 일하는 로봇에 적합하다.
                    </li>
                </ul>}
            />

            <SampleTreeVsRoadmapLive/>

            <h2>{t("Guarantees", "보장")}</h2>
            <T
                en={<p>
                    The guarantees are weaker than those of graph search, and much later work aimed to
                    strengthen them. Basic RRT and PRM are <em>probabilistically complete</em>: if a
                    solution exists, the probability of finding one approaches 1 as the number of samples
                    grows. RRT* (Karaman &amp; Frazzoli, 2011) added <em>asymptotic optimality</em>: the
                    returned path converges to the optimum as samples grow, at the cost of rewiring work
                    per sample. Informed and batch variants (Informed RRT*, BIT* and its successors) speed
                    up that convergence by focusing samples where an improvement is possible.
                </p>}
                ko={<p>
                    보장은 graph search보다 약하고, 이후 연구의 상당수가 이를 강화하려 했다. 기본 RRT와 PRM은{" "}
                    <em>probabilistically complete</em>하다. 해가 존재하면 sample이 늘수록 찾을 확률이 1에 가까워진다.
                    RRT*(Karaman &amp; Frazzoli, 2011)는 <em>asymptotic optimality</em>를 더했다. sample이 늘수록 반환 경로가
                    최적으로 수렴하지만, sample마다 rewiring 계산이 추가된다. informed·batch 변형(Informed RRT*,
                    BIT*와 후속 알고리즘)은 개선 가능성이 있는 영역에 sample을 집중해 수렴을 앞당긴다.
                </p>}
            />

            <h2>{t("Overview of the Algorithms", "알고리즘 분류")}</h2>
            <T
                en={<ul>
                    <li><strong>Feasibility first</strong> — RRT (grow a tree), RRT-Connect (grow
                        two, from both ends), PRM (build a roadmap).</li>
                    <li><strong>Optimality</strong> — RRT* and PRM* (rewire / connect at the radius
                        that preserves asymptotic optimality), plus accelerations like Fast-RRT
                        that keep the rewire and speed up the search.</li>
                    <li><strong>Informed &amp; batch</strong> — Informed RRT* (sample the ellipsoid
                        that can improve the solution), FMT* (marching over a batch), BIT*, ABIT*,
                        AIT*, EIT*, FCIT* (batches + heuristically ordered edge processing).</li>
                    <li><strong>Kinodynamic</strong> — SST, Kinodynamic RRT*, LQR-RRT* (plan
                        directly over dynamics, where steering exactly is hard or impossible).</li>
                </ul>}
                ko={<ul>
                    <li><strong>Feasibility 우선</strong>: RRT(트리 하나), RRT-Connect(양끝에서
                        둘), PRM(roadmap 구축).</li>
                    <li><strong>최적성</strong>: RRT*와 PRM*(asymptotic optimality가 보존되는 반경으로
                        rewire/연결), 그리고 rewire를 유지한 채 탐색을 가속하는 Fast-RRT.</li>
                    <li><strong>Informed &amp; batch</strong>: Informed RRT*(해를 개선할 수 있는
                        타원체만 sampling), FMT*(batch 단위 전파), BIT*, ABIT*, AIT*, EIT*,
                        FCIT*(batch와 heuristic 순서의 edge 처리).</li>
                    <li><strong>Kinodynamic</strong>: SST, Kinodynamic RRT*, LQR-RRT*(정확한 steer가
                        어렵거나 불가능한 dynamics 위에서 직접 계획).</li>
                </ul>}
            />
        </>
    )
}

export default Sampling
