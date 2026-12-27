import {ReactNode} from "react";
import {T, useTr} from "../../../libs/i18n";
import Terms from "../../../components/math/Terms";
import {BlockMath, InlineMath} from "../../../components/math/Tex";
import ElasticBandsSandbox from "../../../components/panels/local/elastic_bands/ElasticBandsSandbox";
import EbSymmetryStallDemo from "../../../components/panels/local/elastic_bands/EbSymmetryStallDemo";
import BandForcesFigure from "../../../components/panels/local/elastic_bands/BandForcesFigure";
import CodeTabs from "../../../components/CodeTabs";
import Pseudocode from "../../../components/Pseudocode";
import elasticBandsPy from "../../../../../python/navigation/local_planning/band/elastic_bands.py?raw";
import elasticBandsHpp from "../../../../../cpp/include/navigation/local_planning/band/elastic_bands.hpp?raw";
import elasticBandsCpp from "../../../../../cpp/src/local_planning/band/elastic_bands.cpp?raw";

const REPO = "https://github.com/robotics-study/navigation/blob/main"

// 접이식 유도 블록. 다른 알고리즘 페이지와 같은 패턴(본문은 직관, 형식적 전개는 원할 때만 편다).
const Proof = ({title, children}: {title: string; children: ReactNode}) => (
    <details className="border border-border rounded-xl px-4 py-3 my-4 bg-surface">
        <summary className="font-semibold cursor-pointer select-none">{title}</summary>
        <div className="pt-3">{children}</div>
    </details>
)

const ElasticBands = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    The local planners on the previous pages either track a fixed reference path or react to
                    obstacles moment by moment. Neither kind both keeps a path and bends it around obstacles
                    the path did not anticipate. Elastic Bands, introduced by Sean Quinlan and Oussama Khatib
                    in 1993, represents the free corridor around the path directly. It is a series of discs
                    strung along the path, each sized to the free space around its center. Every control tick,
                    two simple forces reshape the band so that it stays taut and clear of obstacles while
                    still following the original path.
                </p>}
                ko={<p>
                    앞선 페이지의 local planner는 고정된 참조 경로를 그대로 따라가거나, 매 순간 장애물에
                    반응한다. 경로를 유지하면서 예상하지 못한 장애물에 맞춰 그 경로를 휘게 하는 방법은
                    아직 없었다. Sean Quinlan과 Oussama Khatib가 1993년에 발표한 Elastic Bands는 경로
                    주변의 빈 통로를 직접 표현한다. 경로를 따라 원반(bubble)을 연달아 늘어놓고, 각 원반의 크기를
                    그 중심 주변의 여유 공간에 맞춘다. 매 제어 tick마다 두 가지 힘이 이 band를 변형한다.
                    그 결과 band는 팽팽함을 유지하고 장애물을 피하면서도 원래 경로를 따라간다.
                </p>}
            />

            <h2>{t("Bubbles and the Band", "Bubble과 band")}</h2>
            <T
                en={<p>
                    A band is a sequence of <strong>bubbles</strong> <InlineMath math="(c_0, \rho_0), \ldots,
                    (c_{N-1}, \rho_{N-1})"/>. Each bubble is a center point in world coordinates paired with a
                    radius. The radius is not a tuning parameter. It is the clearance at that point, read from
                    the map:
                </p>}
                ko={<p>
                    band는 <strong>bubble</strong>의 열 <InlineMath math="(c_0, \rho_0), \ldots, (c_{N-1},
                    \rho_{N-1})"/>이다. bubble 하나는 world 좌표의 중심점과 반경으로 이루어진다. 반경은
                    튜닝하는 값이 아니라 그 지점의 clearance를 지도에서 읽은 값이다:
                </p>}
            />
            <BlockMath math="\rho(c) = \min\big(\text{distance\_to\_nearest}(c),\ \rho_{\max}\big)"/>
            <T
                en={<Terms items={[
                    ["\\rho(c)", "clearance at point c, used as the radius of the bubble centered there"],
                    ["\\text{distance\\_to\\_nearest}(c)", "distance from c to the nearest occupied cell on the map"],
                    ["\\rho_{\\max}", "a fixed cap on bubble radius, so that one bubble in an open room does not cover the whole band"],
                ]}/>}
                ko={<Terms items={[
                    ["\\rho(c)", "점 c의 clearance. 그 자리에 놓인 bubble의 반경"],
                    ["\\text{distance\\_to\\_nearest}(c)", "c에서 지도 위 가장 가까운 occupied cell까지의 거리"],
                    ["\\rho_{\\max}", "bubble 반경의 고정 상한. 넓은 공간에서 bubble 하나가 band 전체를 덮지 않게 한다"],
                ]}/>}
            />
            <T
                en={<p>
                    The two endpoints are fixed anchors. <InlineMath math="c_0"/> is re-pinned to the robot's
                    executed pose every tick, and <InlineMath math="c_{N-1}"/> to the goal. The interior
                    bubbles are free to move. As long as consecutive bubbles overlap, the line through their
                    centers from robot to goal is collision-free for a point robot, whatever shape the band
                    takes. A robot with a body also needs every radius on the band to exceed its footprint
                    radius, which is what the minimum radius <InlineMath math="\rho_{\min}"/> in the validity
                    check below is for.
                </p>}
                ko={<p>
                    양 끝점은 고정점이다. <InlineMath math="c_0"/>는 매 tick 로봇이 실제로 도달한 pose에,{" "}
                    <InlineMath math="c_{N-1}"/>은 goal에 고정된다. 내부 bubble은 자유롭게 움직인다. 인접한
                    bubble끼리 겹쳐 있으면 band가 어떤 모양으로 휘든 중심을 이은 선은 로봇에서 goal까지
                    충돌이 없다. 이 보장은 점 로봇에 대한 것이다. 크기가 있는 로봇이라면 band 위의 반경이
                    footprint 반경보다도 커야 하고, 아래 유효성 검사의 최소 반경{" "}
                    <InlineMath math="\rho_{\min}"/>이 그 역할을 한다.
                </p>}
            />

            <Proof title={t(
                "Why overlapping bubbles guarantee a collision-free corridor",
                "겹치는 bubble이 왜 충돌 없는 통로를 보장하는가",
            )}>
                <T
                    en={<>
                        <p>
                            <strong>Setup.</strong> Each bubble is the open disc of points closer to its center
                            than the clearance read off the map, so it holds no obstacle:
                        </p>
                        <BlockMath math="B_i = \{\, x : \lVert x - c_i \rVert < \rho_i \,\}, \qquad \rho_i = \text{distance\_to\_nearest}(c_i)"/>
                        <Terms items={[
                            ["B_i", "the open disc occupied by bubble i"],
                            ["x", "any world-space point"],
                            ["c_i,\\ \\rho_i", "center and radius of bubble i"],
                            ["\\text{distance\\_to\\_nearest}(c_i)", <>distance from <InlineMath math="c_i"/> to the
                                nearest obstacle. Every obstacle point is at least <InlineMath math="\rho_i"/> away,
                                so no obstacle lies inside <InlineMath math="B_i"/></>],
                        ]}/>
                        <p>
                            <strong>Claim.</strong> If two consecutive bubbles overlap, the straight segment
                            joining their centers is covered by their two discs. Take the overlap condition and
                            parametrize the segment:
                        </p>
                        <BlockMath math="\lVert c_i - c_{i+1} \rVert < \rho_i + \rho_{i+1}, \qquad p(t) = (1-t)\,c_i + t\,c_{i+1}, \quad t \in [0, 1]"/>
                        <Terms items={[
                            ["c_i,\\ c_{i+1}", "centers of two consecutive bubbles"],
                            ["\\rho_i,\\ \\rho_{i+1}", "their radii"],
                            ["p(t)", <>point sweeping the segment from <InlineMath math="c_i"/> (at{" "}
                                <InlineMath math="t=0"/>) to <InlineMath math="c_{i+1}"/> (at{" "}
                                <InlineMath math="t=1"/>)</>],
                            ["t", "normalized position along that segment"],
                        ]}/>
                        <p>
                            The distances from <InlineMath math="p(t)"/> to the two endpoints are linear
                            in <InlineMath math="t"/>:
                        </p>
                        <BlockMath math="\lVert p(t) - c_i \rVert = t\,D, \qquad \lVert p(t) - c_{i+1} \rVert = (1-t)\,D, \qquad D = \lVert c_{i+1} - c_i \rVert"/>
                        <Terms items={[
                            ["D", "distance between the two centers"],
                            ["t\\,D,\\ (1-t)\\,D", <>distances from <InlineMath math="p(t)"/> to{" "}
                                <InlineMath math="c_i"/> and to <InlineMath math="c_{i+1}"/></>],
                        ]}/>
                        <p>
                            Suppose some point of the segment lies outside <em>both</em> discs. Then both
                            distances are at least the corresponding radius:
                        </p>
                        <BlockMath math="t\,D \ge \rho_i \quad\text{and}\quad (1-t)\,D \ge \rho_{i+1}"/>
                        <Terms items={[
                            ["t\\,D \\ge \\rho_i", <><InlineMath math="p(t)"/> lies outside bubble i</>],
                            ["(1-t)\\,D \\ge \\rho_{i+1}", <><InlineMath math="p(t)"/> lies outside bubble i+1</>],
                        ]}/>
                        <p>Adding the two inequalities makes the <InlineMath math="t"/> cancel:</p>
                        <BlockMath math="D = t\,D + (1-t)\,D \ge \rho_i + \rho_{i+1}"/>
                        <Terms items={[
                            ["D \\ge \\rho_i + \\rho_{i+1}", "the two centers would be at least the summed radii apart"],
                        ]}/>
                        <p>
                            This contradicts the overlap condition <InlineMath math="D < \rho_i + \rho_{i+1}"/>.
                            So no point of the segment is outside both discs. Every point lies in{" "}
                            <InlineMath math="B_i \cup B_{i+1}"/>, which holds no obstacle. Applying this to
                            every consecutive pair along <InlineMath math="c_0 \to c_1 \to \cdots \to c_{N-1}"/>{" "}
                            covers the whole polyline, so it is collision-free from end to end.
                        </p>
                        <p>
                            <strong>Margin.</strong> The proof assumes exact distances. On a grid,{" "}
                            <InlineMath math="\text{distance\_to\_nearest}"/> is measured between cell centers and
                            can overestimate the true clearance by up to one cell diagonal. The maintenance step
                            therefore enforces a stricter overlap:
                        </p>
                        <BlockMath math="\lVert c_i - c_{i+1} \rVert < 0.7\,(\rho_i + \rho_{i+1})"/>
                        <Terms items={[
                            ["0.7", <>the overlap factor. Being below 1, it makes neighboring bubbles interpenetrate
                                instead of merely touching, which leaves slack against the boundary
                                case <InlineMath math="D = \rho_i + \rho_{i+1}"/></>],
                        ]}/>
                    </>}
                    ko={<>
                        <p>
                            <strong>가정.</strong> 각 bubble은 중심까지의 거리가 지도에서 읽은 clearance보다
                            작은 점들의 열린 원반이다. 따라서 그 안에는 장애물이 없다:
                        </p>
                        <BlockMath math="B_i = \{\, x : \lVert x - c_i \rVert < \rho_i \,\}, \qquad \rho_i = \text{distance\_to\_nearest}(c_i)"/>
                        <Terms items={[
                            ["B_i", "bubble i가 차지하는 열린 원반"],
                            ["x", "임의의 world 좌표 점"],
                            ["c_i,\\ \\rho_i", "bubble i의 중심과 반경"],
                            ["\\text{distance\\_to\\_nearest}(c_i)", <><InlineMath math="c_i"/>에서 가장 가까운
                                장애물까지의 거리. 모든 장애물 점은 최소 <InlineMath math="\rho_i"/>만큼 떨어져
                                있으므로 <InlineMath math="B_i"/> 안에는 장애물이 없다</>],
                        ]}/>
                        <p>
                            <strong>주장.</strong> 인접한 두 bubble이 겹치면 두 중심을 잇는 선분은 두 원반으로
                            덮인다. 겹침 조건과 선분의 매개변수 표현은 다음과 같다:
                        </p>
                        <BlockMath math="\lVert c_i - c_{i+1} \rVert < \rho_i + \rho_{i+1}, \qquad p(t) = (1-t)\,c_i + t\,c_{i+1}, \quad t \in [0, 1]"/>
                        <Terms items={[
                            ["c_i,\\ c_{i+1}", "인접한 두 bubble의 중심"],
                            ["\\rho_i,\\ \\rho_{i+1}", "그 두 반경"],
                            ["p(t)", <><InlineMath math="c_i"/>(<InlineMath math="t=0"/>)에서{" "}
                                <InlineMath math="c_{i+1}"/>(<InlineMath math="t=1"/>)까지 선분 위를 움직이는 점</>],
                            ["t", "선분 위의 위치를 0에서 1 사이로 나타낸 매개변수"],
                        ]}/>
                        <p>
                            <InlineMath math="p(t)"/>에서 두 끝점까지의 거리는 <InlineMath math="t"/>에 대해
                            선형이다:
                        </p>
                        <BlockMath math="\lVert p(t) - c_i \rVert = t\,D, \qquad \lVert p(t) - c_{i+1} \rVert = (1-t)\,D, \qquad D = \lVert c_{i+1} - c_i \rVert"/>
                        <Terms items={[
                            ["D", "두 중심 사이의 거리"],
                            ["t\\,D,\\ (1-t)\\,D", <><InlineMath math="p(t)"/>에서 <InlineMath math="c_i"/>까지, 그리고{" "}
                                <InlineMath math="c_{i+1}"/>까지의 거리</>],
                        ]}/>
                        <p>
                            선분 위의 어떤 점이 <em>두</em> 원반을 모두 벗어난다고 하자. 그러면 두 거리가 각각
                            해당 반경 이상이다:
                        </p>
                        <BlockMath math="t\,D \ge \rho_i \quad\text{and}\quad (1-t)\,D \ge \rho_{i+1}"/>
                        <Terms items={[
                            ["t\\,D \\ge \\rho_i", <><InlineMath math="p(t)"/>가 bubble i 밖에 있다</>],
                            ["(1-t)\\,D \\ge \\rho_{i+1}", <><InlineMath math="p(t)"/>가 bubble i+1 밖에 있다</>],
                        ]}/>
                        <p>두 부등식을 더하면 <InlineMath math="t"/>가 사라진다:</p>
                        <BlockMath math="D = t\,D + (1-t)\,D \ge \rho_i + \rho_{i+1}"/>
                        <Terms items={[
                            ["D \\ge \\rho_i + \\rho_{i+1}", "두 중심이 반경의 합 이상 떨어져 있다는 뜻"],
                        ]}/>
                        <p>
                            이는 겹침 조건 <InlineMath math="D < \rho_i + \rho_{i+1}"/>과 모순이다. 따라서
                            선분의 어떤 점도 두 원반을 동시에 벗어나지 못한다. 모든 점이{" "}
                            <InlineMath math="B_i \cup B_{i+1}"/> 안에 있고, 그 합집합에는 장애물이 없다. 이를
                            인접한 모든 쌍 <InlineMath math="c_0 \to c_1 \to \cdots \to c_{N-1}"/>에 적용하면
                            polyline 전체가 덮이므로, 처음부터 끝까지 충돌이 없다.
                        </p>
                        <p>
                            <strong>여유.</strong> 위 증명은 거리가 정확하다고 가정한다. grid에서{" "}
                            <InlineMath math="\text{distance\_to\_nearest}"/>는 셀 중심 사이의 거리라서 실제
                            clearance보다 최대 셀 대각선 길이만큼 클 수 있다. 그래서 maintenance 단계는 더 엄격한
                            겹침을 요구한다:
                        </p>
                        <BlockMath math="\lVert c_i - c_{i+1} \rVert < 0.7\,(\rho_i + \rho_{i+1})"/>
                        <Terms items={[
                            ["0.7", <>overlap factor. 1보다 작아서 bubble들이 맞닿는 데 그치지 않고 서로 겹치게
                                하며, 경계인 <InlineMath math="D = \rho_i + \rho_{i+1}"/>까지 여유를 남긴다</>],
                        ]}/>
                    </>}
                />
            </Proof>

            <h2>{t("Forces on the Band", "band에 작용하는 힘")}</h2>
            <T
                en={<p>
                    Two forces act on the interior bubbles in every deformation pass. The first is purely
                    geometric and ignores obstacles. It adds the unit vectors toward the two neighbors, which
                    pulls the bubble toward the inside of the bend:
                </p>}
                ko={<p>
                    변형 반복마다 두 힘이 내부 bubble에 작용한다. 첫 번째는 순전히 기하적인 힘이고 장애물은
                    고려하지 않는다. 양 이웃을 향한 단위 벡터를 더한 것으로, band가 꺾인 안쪽으로 bubble을
                    당긴다:
                </p>}
            />
            <BlockMath math="f_{c,i} = k_{\text{contraction}} \left( \frac{c_{i-1} - c_i}{\lVert c_{i-1} - c_i \rVert} + \frac{c_{i+1} - c_i}{\lVert c_{i+1} - c_i \rVert} \right)"/>
            <T
                en={<Terms items={[
                    ["f_{c,i}", "internal contraction force on interior bubble i, keeping the band taut between its neighbors"],
                    ["c_{i-1},\\ c_i,\\ c_{i+1}", "centers of bubble i and its two immediate neighbors along the band"],
                    ["k_{\\text{contraction}}", "contraction gain. Larger values tighten the band more strongly"],
                ]}/>}
                ko={<Terms items={[
                    ["f_{c,i}", "내부 bubble i에 작용하는 contraction force. 양 이웃 쪽으로 당겨 팽팽하게 만든다"],
                    ["c_{i-1},\\ c_i,\\ c_{i+1}", "bubble i와 band에서 바로 앞뒤에 있는 두 이웃의 중심"],
                    ["k_{\\text{contraction}}", "contraction force gain. 클수록 band를 세게 당긴다"],
                ]}/>}
            />
            <T
                en={<p>
                    The second force brings in the map. A finite-difference gradient of clearance is of little
                    use here, because <InlineMath math="\text{distance\_to\_nearest}"/> is quantized to the
                    grid. A small step almost never changes its value, so the gradient is zero almost
                    everywhere. Instead, every occupied cell within an influence radius pushes separately, and
                    the pushes are summed:
                </p>}
                ko={<p>
                    두 번째 힘은 지도를 반영한다. clearance를 finite difference해서 얻은 gradient는 여기서 거의 쓸모가
                    없다. <InlineMath math="\text{distance\_to\_nearest}"/>가 grid 단위로 양자화돼 있어, 조금
                    움직여서는 값이 거의 바뀌지 않고 gradient가 대부분의 위치에서 0이 되기 때문이다. 대신 영향
                    반경 안의 occupied cell이 각각 bubble을 밀어내게 하고 그 힘을 모두 더한다:
                </p>}
            />
            <BlockMath math="f_{r,i} = k_{\text{repulsion}} \sum_{o \,\in\, \mathcal{O}(c_i,\, \rho_{\text{influence}})} \big(\rho_{\text{influence}} - d_o\big) \frac{c_i - o}{d_o}, \qquad d_o = \lVert c_i - o \rVert"/>
            <T
                en={<Terms items={[
                    ["f_{r,i}", "external repulsion force on interior bubble i, before tangent removal"],
                    ["\\mathcal{O}(c_i,\\ \\rho_{\\text{influence}})", <>all occupied cell centers within radius{" "}
                        <InlineMath math="\rho_{\text{influence}}"/> of <InlineMath math="c_i"/></>],
                    ["o", "one such occupied cell center"],
                    ["d_o", <>distance from <InlineMath math="c_i"/> to <InlineMath math="o"/>. Terms
                        with <InlineMath math="d_o \approx 0"/> are skipped to avoid dividing by zero</>],
                    ["k_{\\text{repulsion}}", "repulsion gain"],
                    ["\\rho_{\\text{influence}}", "influence radius. Obstacles farther than this contribute nothing"],
                ]}/>}
                ko={<Terms items={[
                    ["f_{r,i}", "내부 bubble i에 작용하는 외부 repulsive force. 접선 제거 전 값"],
                    ["\\mathcal{O}(c_i,\\ \\rho_{\\text{influence}})", <><InlineMath math="c_i"/>에서 반경{" "}
                        <InlineMath math="\rho_{\text{influence}}"/> 안에 있는 모든 occupied cell의 중심</>],
                    ["o", "그 안의 occupied cell 중심 하나"],
                    ["d_o", <><InlineMath math="c_i"/>에서 <InlineMath math="o"/>까지의 거리. 0으로 나누지 않도록{" "}
                        <InlineMath math="d_o \approx 0"/>인 항은 건너뛴다</>],
                    ["k_{\\text{repulsion}}", "repulsive force gain"],
                    ["\\rho_{\\text{influence}}", "영향 반경. 이보다 먼 장애물은 아무 기여도 하지 않는다"],
                ]}/>}
            />
            <T
                en={<p>
                    Summing over all nearby occupied cells matters when a bubble starts out inside an obstacle
                    several cells wide, because the raw reference path cut through it. The nearest cell alone
                    could push the bubble further inward, whereas the sum over the surrounding cells generally
                    points out of the obstacle. A perfectly symmetric placement is the exception. The opposing
                    pushes cancel and the bubble does not move, as the section on symmetric obstacles below shows. The
                    last step is <strong>tangent removal</strong>, a new term applied to the repulsion only:
                </p>}
                ko={<p>
                    주변의 occupied cell을 모두 합산하는 이유는 bubble이 장애물 내부에서 시작할 수 있기 때문이다.
                    원본 참조 경로가 여러 셀 크기의 장애물을 관통하면 이런 일이 생긴다. 이때 가장 가까운 셀
                    하나만 보면 힘이 오히려 안쪽을 가리킬 수 있지만, 주변 셀의 힘을 모두 합치면 대체로 장애물
                    바깥을 향한다. 완벽하게 대칭인 배치는 예외다. 반대편에서 오는 힘이 서로 상쇄되어 bubble이
                    움직이지 않는다. 아래 대칭 장애물 절에서 이 경우를 다룬다. 마지막 단계는 repulsive force에만 적용하는{" "}
                    <strong>접선 제거</strong>이며, 여기서 새로 도입하는 항이다:
                </p>}
            />
            <BlockMath math="\hat t_i = \frac{c_{i+1} - c_{i-1}}{\lVert c_{i+1} - c_{i-1} \rVert}, \qquad \tilde f_i = f_{c,i} + f_{r,i} - (f_{r,i} \cdot \hat t_i)\, \hat t_i"/>
            <T
                en={<Terms items={[
                    ["\\hat t_i", "unit tangent of the band at bubble i, pointing from the previous neighbor to the next (new term)"],
                    ["\\tilde f_i", "net force applied to bubble i in this pass: contraction plus repulsion without its tangential component (new term)"],
                    ["f_{c,i},\\ f_{r,i}", "contraction and raw repulsion, as defined above"],
                ]}/>}
                ko={<Terms items={[
                    ["\\hat t_i", "bubble i에서 band의 단위 접선 벡터. 이전 이웃에서 다음 이웃을 향한다 (새로 도입된 항)"],
                    ["\\tilde f_i", "이번 반복에서 bubble i에 적용하는 알짜 힘. contraction force에 접선 성분을 뺀 repulsive force를 더한 값 (새로 도입된 항)"],
                    ["f_{c,i},\\ f_{r,i}", "위에서 정의한 contraction force와 접선 제거 전 repulsive force"],
                ]}/>}
            />
            <T
                en={<p>
                    Quinlan and Khatib's original method removes the tangential component of the <em>total</em>{" "}
                    force, contraction and repulsion together, so a deformation step moves a bubble only
                    perpendicular to the band. This implementation removes the tangential part of the{" "}
                    <em>repulsion alone</em> and leaves the contraction untouched. The along-band component of
                    the repulsion does not move the band away from obstacles. It only slides bubbles toward each
                    other. The along-band component of the contraction, in contrast, helps shorten the band. The
                    derivation below shows that contraction is gradient descent on band length, and projecting
                    this component away would weaken it. Neither force spaces the bubbles evenly. The normalized
                    contraction used here is zero for collinear bubbles no matter how far apart they are, so
                    spacing is restored by the insert/delete maintenance step of The Algorithm section.
                </p>}
                ko={<p>
                    Quinlan과 Khatib의 원 논문은 contraction force와 repulsive force를 합친 <em>총 힘</em>에서 접선 성분을
                    제거한다. 그래서 변형 한 번에 bubble은 band에 수직인 방향으로만 움직인다. 이 구현은{" "}
                    <em>repulsive force에서만</em> 접선 성분을 제거하고 contraction force는 그대로 둔다. repulsive force의 band 방향 성분은
                    band를 장애물에서 떼어 놓지 못하고 bubble들을 서로 가까워지게 할 뿐이다. 반면 contraction force의 band
                    방향 성분은 band를 짧게 만드는 데 기여한다. 아래 유도에서 보듯 contraction force는 band 길이에 대한
                    gradient descent이므로, 이 성분을 없애면 효과가 약해진다. 두 힘 모두 bubble 간격을 고르게
                    만들지는 않는다. 여기서 쓰는 정규화된 contraction force는 일직선으로 놓인 bubble들에 대해 간격과
                    무관하게 0이다. 간격은 뒤의 알고리즘 절에 나오는 삽입·삭제 maintenance 단계가 맞춘다.
                </p>}
            />
            <BandForcesFigure/>

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<>
                    <ul>
                        <li><strong>Cost: <InlineMath math="O(N \cdot \text{deform\_iterations})"/> per
                            tick.</strong> Each of the fixed <InlineMath math="\text{deform\_iterations}"/>{" "}
                            passes visits every interior bubble once and queries the map for occupied cells within
                            the influence radius. The band reaches all the way to the goal, so the bubble
                            count <InlineMath math="N"/> grows with the remaining distance, up to a fixed
                            maximum.</li>
                        <li><strong>No optimality and no completeness guarantee.</strong> The band settles into{" "}
                            <em>a</em> local balance between tautness and clearance, which need not be the shortest
                            or safest corridor. This is the same local-minimum limitation that force-based reactive
                            methods share.</li>
                        <li><strong>Local corridor repair, not a planner.</strong> A band only deforms the
                            corridor it already has. If the forces cannot push it clear of a blockage, the validity
                            check in the next section declares the band broken.</li>
                        <li><strong>Reacts to map changes without a replanning trigger.</strong> Every tick
                            deforms the band from its current shape instead of solving from scratch. A wall painted
                            or erased mid-episode simply changes the forces in the next deformation pass.</li>
                    </ul>
                </>}
                ko={<>
                    <ul>
                        <li><strong>비용: tick당 <InlineMath math="O(N \cdot \text{deform\_iterations})"/>.</strong>{" "}
                            고정된 <InlineMath math="\text{deform\_iterations}"/>회의 반복마다 모든 내부 bubble을
                            한 번씩 방문하고, 영향 반경 안의 occupied cell을 지도에 query한다. band는 goal까지 이어지므로
                            bubble 수 <InlineMath math="N"/>은 남은 거리에 따라 늘어나며, 고정된 상한이 있다.</li>
                        <li><strong>최적성도 completeness도 보장하지 않는다.</strong> band는 팽팽함과 clearance가 국소적으로
                            균형을 이루는 <em>어떤</em> 상태에 머문다. 그 통로가 가장 짧거나 안전하다는 보장은 없다.
                            힘 기반 reactive 방법에 공통된 local minimum 한계다.</li>
                        <li><strong>통로를 국소적으로 repair할 뿐 planner는 아니다.</strong> band는 이미 가진 통로만
                            변형한다. 힘으로 밀어서 장애물을 벗어나지 못하면 다음 절의 유효성 검사가 band를 broken으로
                            선언한다.</li>
                        <li><strong>replanning 트리거 없이 지도 변화에 반응한다.</strong> 매 tick 처음부터 다시 풀지 않고
                            현재 모양에서 이어서 변형한다. 에피소드 중간에 벽을 그리거나 지우면 다음 변형 반복의 힘에
                            그대로 반영된다.</li>
                    </ul>
                </>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    The only state kept between ticks is the band itself, the list of bubbles. Every tick
                    re-pins the endpoints, deforms the interior a fixed number of times, repairs the bubble
                    spacing, and then extracts a command from the resulting band.
                </p>}
                ko={<p>
                    tick 사이에 유지되는 상태는 bubble 목록인 band뿐이다. 매 tick 양 끝점을 다시 고정하고,
                    내부를 고정 횟수만큼 변형하고, bubble 간격을 repair한 뒤, 그 band에서 명령을 뽑는다.
                </p>}
            />
            <Pseudocode code={`if band is empty:                                                    # 1
    band ← resample(reference_path, bubble_spacing)                  # 2
    band ← [robot] + band + [goal]
    for k in 1..repair_iterations: deform_once(band)                 # 3
    if not maintain(band): return broken()                           # 4
while len(band) > 2 and dist(robot, band[1].c) <= band[1].rho:        # 5
    pop_front(band)
band[0].c ← robot_xy                                                 # 6
for k in 1..deform_iterations:                                        # 7
    deform_once(band)                                                 # 8
if not maintain(band): return broken()                                # 9
emit(band_updated)                                                    # 10
target ← point_at_arclength(band, lookahead_distance)                 # 11
alpha ← wrap(atan2(target_y - y, target_x - x) - theta)
v ← v_max * max(cos(alpha), 0)                                        # 12
omega ← clamp(heading_gain * alpha, -omega_max, omega_max)
return (v, omega)`}/>
            <T
                en={<ol>
                    <li>There is no band left from the last tick. This is the first tick, <code>reset()</code> was
                        just called, or the previous tick broke the band. Build a new one from scratch.</li>
                    <li>Resample the reference path at even arc-length spacing, then add the robot's current
                        position in front and the goal behind.</li>
                    <li><strong>Pitfall:</strong> if the raw reference path cuts through an obstacle, the new band
                        contains bubbles with zero clearance. Running the validity check immediately would declare
                        it broken before it had a chance to move, so a fixed number of repair passes runs first and
                        lets the repulsion push those bubbles out. The displacement limit is half the bubble radius
                        but never less than a fixed minimum, so a bubble of radius 0 can still move.</li>
                    <li>Now run the validity check. If some bubble is still below the minimum radius after the
                        repair, declare the band broken and stop the robot for this tick.</li>
                    <li>Front-pruning: drop the bubbles the robot has already passed. If the robot is inside the
                        next bubble's disc, the front bubble is deleted and the next one becomes the new head.
                        Step 6 then pins that head to the robot.</li>
                    <li>Re-pin the front to the pose the robot actually reached, not the pose it was commanded
                        toward.</li>
                    <li>Deform a fixed number of times. There is no early exit, even if the band looks settled
                        after one pass, so the same input always goes through the same computation.</li>
                    <li>Each pass computes every force from a snapshot of the band taken at the start of the pass,
                        then applies all displacements together. The order in which bubbles are visited therefore
                        does not affect the result.</li>
                    <li><strong>Another pitfall:</strong> deformation can leave bubbles too far apart to overlap, or
                        push one below the minimum radius, for example when a wall is painted across the band
                        mid-episode. Maintenance inserts and deletes bubbles and re-checks validity before the band
                        is used.</li>
                    <li>Record the valid band in the trace. A broken band is recorded too, with a broken flag, before
                        it is discarded.</li>
                    <li>The target is a point on the band's own polyline, a fixed arc length ahead of the robot. It
                        is not taken from the original reference path.</li>
                    <li>Steer toward it with proportional heading control. The whole band is re-deformed every tick
                        and always starts at the robot, so the lookahead-circle intersection used by Pure Pursuit is
                        not needed.</li>
                </ol>}
                ko={<ol>
                    <li>지난 tick에서 넘어온 band가 없는 경우다. 첫 tick이거나, <code>reset()</code> 직후이거나,
                        직전 tick에서 band가 broken된 때다. 이때는 band를 처음부터 새로 만든다.</li>
                    <li>참조 경로를 균등한 arc-length 간격으로 resample하고, 앞에는 로봇의 현재 위치를, 뒤에는
                        goal을 붙인다.</li>
                    <li><strong>주의할 점.</strong> 원본 참조 경로가 장애물을 관통하면 새 band에 clearance가 0인 bubble이
                        생긴다. 곧바로 유효성 검사를 하면 움직여 보기도 전에 broken이 된다. 그래서 정해진 횟수의
                        repair 반복을 먼저 돌려 repulsive force가 그 bubble을 밀어내게 한다. 한 번에 움직이는 거리의 한도는
                        bubble 반경의 절반이지만 고정된 최솟값보다 작아지지는 않는다. 그래서 반경이 0인 bubble도
                        움직일 수 있다.</li>
                    <li>이제 유효성을 검사한다. repair 뒤에도 최소 반경에 못 미치는 bubble이 있으면 band를 broken으로
                        선언하고 이번 tick은 정지한다.</li>
                    <li>front-pruning. 로봇이 이미 지나친 bubble을 버린다. 로봇이 다음 bubble의 원반 안에 있으면 맨
                        앞 bubble을 지우고 다음 bubble을 새 앞머리로 삼는다. 6단계에서 그 앞머리를 로봇 위치에
                        고정한다.</li>
                    <li>맨 앞 bubble을 로봇이 실제로 도달한 pose에 다시 고정한다. 명령했던 pose가 아니다.</li>
                    <li>고정된 횟수만큼 변형한다. 한 번 만에 안정된 것처럼 보여도 early termination하지 않는다. 그래서 같은
                        입력은 항상 같은 계산을 거친다.</li>
                    <li>매 반복은 시작 시점의 band 스냅샷으로 모든 힘을 계산한 뒤 변위를 한꺼번에 적용한다. 그래서
                        bubble을 방문하는 순서가 결과에 영향을 주지 않는다.</li>
                    <li><strong>또 하나 주의할 점.</strong> 변형하고 나면 bubble 사이가 겹치지 않을 만큼 벌어지거나, 어떤
                        bubble이 최소 반경 아래로 줄어들 수 있다. 에피소드 중간에 band 위로 벽을 그린 경우가 그렇다.
                        maintenance가 bubble을 삽입·삭제하고 유효성을 다시 검사한 뒤에야 band를 사용한다.</li>
                    <li>유효한 band를 trace에 기록한다. broken된 band도 broken 표시와 함께 기록한 뒤 버린다.</li>
                    <li>목표점은 band의 polyline 위에서 로봇보다 고정 arc-length만큼 앞선 점이다. 원본 참조 경로에서
                        뽑지 않는다.</li>
                    <li>비례 heading 제어로 그 점을 향해 조향한다. band는 매 tick 통째로 다시 변형되고 항상 로봇
                        위치에서 시작하므로, Pure Pursuit이 쓰는 lookahead 원 교차 계산은 필요 없다.</li>
                </ol>}
            />

            <Proof title={t(
                "Derivation (contraction is gradient descent on band length)",
                "유도 (contraction force는 band 길이의 gradient descent다)",
            )}>
                <T
                    en={<>
                        <p>
                            <strong>Setup.</strong> Define the band's total polyline length as a function of
                            every bubble center:
                        </p>
                        <BlockMath math="L(c_0, \ldots, c_{N-1}) = \sum_{k=0}^{N-2} \lVert c_{k+1} - c_k \rVert"/>
                        <Terms items={[
                            ["L", "total arc length of the band's center polyline"],
                            ["c_0, \\ldots, c_{N-1}", "every bubble center, endpoints included"],
                        ]}/>
                        <p>
                            For an interior bubble <InlineMath math="i"/>, only two terms of the sum contain{" "}
                            <InlineMath math="c_i"/>: the segments just before and just after it.
                            Differentiating each with the standard identity{" "}
                            <InlineMath math="\partial \lVert v \rVert / \partial v = v / \lVert v \rVert"/>:
                        </p>
                        <BlockMath math="\frac{\partial L}{\partial c_i} = \frac{c_i - c_{i-1}}{\lVert c_i - c_{i-1} \rVert} + \frac{c_i - c_{i+1}}{\lVert c_{i+1} - c_i \rVert}"/>
                        <Terms items={[
                            ["\\partial L / \\partial c_i", "gradient of total band length with respect to bubble i's center"],
                            ["c_{i-1},\\ c_i,\\ c_{i+1}", "as above: bubble i and its two neighbors"],
                        ]}/>
                        <p>
                            Negate, and absorb the minus sign into each numerator:
                        </p>
                        <BlockMath math="-\frac{\partial L}{\partial c_i} = \frac{c_{i-1} - c_i}{\lVert c_{i-1} - c_i \rVert} + \frac{c_{i+1} - c_i}{\lVert c_{i+1} - c_i \rVert}"/>
                        <Terms items={[
                            ["-\\partial L / \\partial c_i", "negative gradient of band length, the direction that shortens it fastest"],
                        ]}/>
                        <p>
                            The right-hand side is the bracketed sum in the definition of the contraction force.
                            So:
                        </p>
                        <BlockMath math="f_{c,i} = k_{\text{contraction}} \left( -\frac{\partial L}{\partial c_i} \right)"/>
                        <Terms items={[
                            ["f_{c,i}", "the contraction force from the definition above"],
                            ["k_{\\text{contraction}}", "contraction gain. Multiplied by the deformation step size, it acts as the gradient-descent step size"],
                        ]}/>
                        <p>
                            Moving every interior bubble along <InlineMath math="f_{c,i}"/> is therefore one step
                            of gradient descent on the band's total length, with the two endpoints held fixed as
                            boundary conditions. This is the sense in which contraction keeps the band taut.
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>가정.</strong> band의 전체 polyline 길이를 모든 bubble 중심의 함수로
                            정의한다:
                        </p>
                        <BlockMath math="L(c_0, \ldots, c_{N-1}) = \sum_{k=0}^{N-2} \lVert c_{k+1} - c_k \rVert"/>
                        <Terms items={[
                            ["L", "band 중심 polyline의 전체 arc length"],
                            ["c_0, \\ldots, c_{N-1}", "끝점을 포함한 모든 bubble 중심"],
                        ]}/>
                        <p>
                            내부 bubble <InlineMath math="i"/>에 대해, 합에서{" "}
                            <InlineMath math="c_i"/>를 포함하는 항은 바로 앞 구간과 바로 뒤 구간 둘뿐이다. 항등식{" "}
                            <InlineMath math="\partial \lVert v \rVert / \partial v = v / \lVert v
                            \rVert"/>로 각각 미분하면:
                        </p>
                        <BlockMath math="\frac{\partial L}{\partial c_i} = \frac{c_i - c_{i-1}}{\lVert c_i - c_{i-1} \rVert} + \frac{c_i - c_{i+1}}{\lVert c_{i+1} - c_i \rVert}"/>
                        <Terms items={[
                            ["\\partial L / \\partial c_i", "bubble i 중심에 대한 band 전체 길이의 gradient"],
                            ["c_{i-1},\\ c_i,\\ c_{i+1}", "위와 동일. bubble i와 양 이웃의 중심"],
                        ]}/>
                        <p>
                            부호를 뒤집고 마이너스를 각 분자 안으로 넣으면:
                        </p>
                        <BlockMath math="-\frac{\partial L}{\partial c_i} = \frac{c_{i-1} - c_i}{\lVert c_{i-1} - c_i \rVert} + \frac{c_{i+1} - c_i}{\lVert c_{i+1} - c_i \rVert}"/>
                        <Terms items={[
                            ["-\\partial L / \\partial c_i", "band 길이의 음의 gradient. 길이를 가장 빨리 줄이는 방향"],
                        ]}/>
                        <p>
                            우변은 contraction force 정의의 괄호 안 합과 같다. 따라서:
                        </p>
                        <BlockMath math="f_{c,i} = k_{\text{contraction}} \left( -\frac{\partial L}{\partial c_i} \right)"/>
                        <Terms items={[
                            ["f_{c,i}", "위에서 정의한 contraction force"],
                            ["k_{\\text{contraction}}", "contraction force gain. 변형 step 크기와 곱해져 gradient descent의 step 크기가 된다"],
                        ]}/>
                        <p>
                            모든 내부 bubble을 <InlineMath math="f_{c,i}"/> 방향으로 옮기는 것은, 양 끝점을 경계
                            조건으로 고정하고 band 전체 길이에 대해 gradient descent를 한 step 수행하는 것과 같다.
                            contraction force가 band를 팽팽하게 유지한다는 말은 이런 뜻이다.
                        </p>
                    </>}
                />
            </Proof>

            <h2>{t("Force Cancellation on Symmetric Obstacles", "대칭 장애물에서의 힘 상쇄")}</h2>
            <T
                en={<p>
                    The band moves only by a sum of pushes, and the pushes can cancel. When an obstacle straddles
                    the band symmetrically, every occupied cell above the centerline has a mirror image below it.
                    For a bubble on that line, the perpendicular components of the repulsion cancel, and tangent
                    removal discards what is left along the band. With no force to push it sideways, the band stays
                    inside the block and the robot stalls at the start. The demo below reproduces this with the
                    parameters of the main demo. Only the geometry differs, and the block is aligned to cell
                    boundaries so that the symmetry is exact. The main demo places its obstacle asymmetrically for
                    this reason. The local minimum on the Potential Fields page has the same cause, a sum of
                    forces that cancels.
                </p>}
                ko={<p>
                    band는 미는 힘들의 합으로만 움직이고, 이 합은 상쇄될 수 있다. 장애물이 band를 중심으로
                    대칭이면 중심선 위쪽의 모든 occupied cell에 대응하는 셀이 아래쪽에 있다. 중심선 위의 bubble이 받는
                    repulsive force에서 band에 수직인 성분은 서로 상쇄되고, 남은 band 방향 성분은 접선 제거로 사라진다.
                    옆으로 밀어낼 힘이 없으므로 band는 블록 안에 머물고 로봇은 출발점에서 멈춘다. 아래 데모는
                    메인 데모와 같은 파라미터로 이 상황을 재현한다. 다른 것은 기하뿐이며, 블록을 셀 경계에 맞춰
                    대칭이 정확히 성립하게 했다. 메인 데모에서 장애물을 비대칭으로 놓은 것도 이 때문이다.
                    Potential Fields 페이지의 local minimum도 힘의 합이 상쇄되어 생긴다는 점에서 원인이 같다.
                </p>}
            />
            <EbSymmetryStallDemo/>

            <h2>Demo</h2>
            <T
                en={<p>
                    The sandbox below runs Elastic Bands live in your browser. The translucent series of bubbles is
                    the band at the end of this tick's deformation. Bubbles grow in open space and shrink near
                    obstacles and inside gaps. Paint a wall across the band mid-replay and it reacts on the next
                    tick. Erase the wall and the band recovers.
                </p>}
                ko={<p>
                    아래 sandbox는 브라우저에서 Elastic Bands를 직접 실행한다. 반투명한 bubble 열이 이번 tick의
                    변형이 끝난 band다. bubble은 넓은 곳에서 커지고 장애물 근처나 좁은 틈에서 작아진다. 재생 도중
                    band 위에 벽을 그리면 다음 tick부터 반응하고, 지우면 다시 회복한다.
                </p>}
            />
            <ElasticBandsSandbox/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    The implementation below follows the algorithm above: repair-then-validate initialization,
                    front-pruning, Jacobi-style deformation, and overlap maintenance. The code is the repository
                    source itself.
                </p>}
                ko={<p>
                    아래 구현은 위 알고리즘을 그대로 따른다. repair 후 검증하는 초기화, front-pruning, Jacobi 방식
                    변형, overlap maintenance로 이루어진다. 코드는 저장소의 실제 소스다.
                </p>}
            />
            <CodeTabs
                tabs={[
                    {
                        label: "python",
                        lang: "python",
                        files: [
                            {
                                name: "python/navigation/local_planning/band/elastic_bands.py",
                                code: elasticBandsPy,
                                href: `${REPO}/python/navigation/local_planning/band/elastic_bands.py`,
                            },
                        ],
                    },
                    {
                        label: "c++",
                        lang: "cpp",
                        files: [
                            {
                                name: "cpp/include/navigation/local_planning/band/elastic_bands.hpp",
                                code: elasticBandsHpp,
                                href: `${REPO}/cpp/include/navigation/local_planning/band/elastic_bands.hpp`,
                            },
                            {
                                name: "cpp/src/local_planning/band/elastic_bands.cpp",
                                code: elasticBandsCpp,
                                href: `${REPO}/cpp/src/local_planning/band/elastic_bands.cpp`,
                            },
                        ],
                    },
                ]}
                caption={t(
                    "Repair-then-validate initialization, front-pruning, Jacobi deformation, and overlap maintenance, embedded from the repository sources",
                    "repair 후 검증하는 초기화, front-pruning, Jacobi 변형, overlap maintenance. 저장소 소스를 그대로 불러온 것이다",
                )}
            />

            <h2>References</h2>
            <ol>
                <li>
                    S. Quinlan, O. Khatib,{" "}
                    <a href="https://doi.org/10.1109/ROBOT.1993.291936" target="_blank" rel="noopener noreferrer">
                        <em>Elastic Bands: Connecting Path Planning and Control</em>
                    </a>, Proceedings of IEEE International Conference on Robotics and Automation (ICRA), 1993,
                    pp. 802–807.
                </li>
            </ol>
        </>
    )
}

export default ElasticBands
