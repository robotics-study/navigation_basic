import {ReactNode} from "react";
import {T, useTr} from "../../../libs/i18n";
import Terms from "../../../components/math/Terms";
import {BlockMath, InlineMath} from "../../../components/math/Tex";
import MpcSandbox from "../../../components/panels/local/mpc/MpcSandbox";
import MpcNonconvexDemo from "../../../components/panels/local/mpc/MpcNonconvexDemo";
import MpcHorizonFigure from "../../../components/panels/local/mpc/MpcHorizonFigure";
import CodeTabs from "../../../components/CodeTabs";
import Pseudocode from "../../../components/Pseudocode";
import mpcPy from "../../../../../python/navigation/local_planning/predictive/mpc.py?raw";
import mpcHpp from "../../../../../cpp/include/navigation/local_planning/predictive/mpc.hpp?raw";
import mpcCpp from "../../../../../cpp/src/local_planning/predictive/mpc.cpp?raw";

const REPO = "https://github.com/robotics-study/navigation/blob/main"

// 접이식 유도 블록. 다른 알고리즘 페이지와 같은 패턴(본문은 직관, 형식적 전개는 원할 때만 편다).
const Proof = ({title, children}: {title: string; children: ReactNode}) => (
    <details className="border border-border rounded-xl px-4 py-3 my-4 bg-surface">
        <summary className="font-semibold cursor-pointer select-none">{title}</summary>
        <div className="pt-3">{children}</div>
    </details>
)

const Mpc = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    Timed Elastic Band optimizes a sequence of poses and their timing, and handles the constraint
                    that the robot cannot slide sideways as a penalty. Model Predictive Control also
                    optimizes a cost every tick, but its decision variable is
                    the <strong>control sequence</strong> the robot would execute over the next few steps. It
                    rolls that sequence through a motion model and scores the predicted trajectory. It then
                    executes only the first control and optimizes again on the next tick. This repeated
                    replanning over a moving window is called the <em>receding horizon</em>, and it makes MPC
                    a feedback controller rather than a one-shot planner.
                </p>}
                ko={<p>
                    Timed Elastic Band은 pose sequence와 그 시간 배분을 최적화하고, 옆으로 미끄러질 수 없다는
                    제약을 penalty로 다룬다. Model Predictive Control도 매 tick 비용을 최적화하지만, 결정
                    변수가 로봇이 앞으로 몇 스텝 동안 실행할 <strong>control sequence</strong>다. control sequence를 운동
                    모델로 rollout해 예측 trajectory를 만들고 그 비용을 계산한다. 그중 첫 제어만 실행하고 다음 tick에
                    다시 최적화한다. 이렇게 예측 구간을 밀어 가며 매번 다시 푸는 방식을{" "}
                    <em>receding horizon</em>이라 한다. MPC가 한 번 계획하고 끝나는 planner가 아니라 feedback
                    컨트롤러인 이유다.
                </p>}
            />

            <h2>{t("Optimizing the Control Sequence", "control sequence의 최적화")}</h2>
            <T
                en={<p>
                    A pose sequence can bend in ways a differential-drive robot cannot follow, which is why TEB
                    needs a nonholonomic penalty. A control sequence rolled through the unicycle model only
                    produces trajectories that satisfy the kinematics, so no such penalty is needed. The
                    horizon is built by repeating one step:
                </p>}
                ko={<p>
                    pose sequence는 differential drive 로봇이 따라갈 수 없는 모양으로 휠 수 있어서, TEB에는
                    nonholonomic penalty가 필요하다. control sequence를 unicycle 모델로 rollout하면 kinematics를 만족하는 trajectory만
                    나오므로 그런 penalty가 필요 없다. horizon은 다음 한 스텝을 반복해 만든다:
                </p>}
            />
            <BlockMath math="x_{k+1} = f(x_k, u_k), \qquad x_k = (x, y, \theta),\quad u_k = (v_k, \omega_k),\quad k = 0, \ldots, H-1"/>
            <T
                en={<Terms items={[
                    ["x_k", "predicted state at step k: 2D position and heading. x_0 is the robot's current pose, held fixed"],
                    ["u_k", "control applied at step k: forward speed v_k and turn rate \\omega_k. This is the optimizer's decision variable"],
                    ["f", "one-step unicycle motion model: the closed-form circular arc for constant (v, \\omega) over one interval h"],
                    ["h", "prediction step, equal to the control period \\Delta t"],
                    ["H", "horizon length: the number of steps predicted ahead each tick"],
                    ["U", <>the full control sequence <InlineMath math="U = [u_0, \ldots, u_{H-1}]"/> that MPC optimizes</>],
                ]}/>}
                ko={<Terms items={[
                    ["x_k", "스텝 k의 예측 상태. 2D 위치와 heading. x_0는 로봇의 현재 pose로 고정"],
                    ["u_k", "스텝 k에 가하는 제어. 전진 속도 v_k와 angular velocity \\omega_k. 최적화의 decision variable"],
                    ["f", "한 스텝 unicycle motion model. 구간 h 동안 (v, \\omega)가 일정할 때의 closed form arc"],
                    ["h", "예측 스텝. 제어 주기 \\Delta t와 같다"],
                    ["H", "horizon 길이. 매 tick 앞으로 예측하는 스텝 수"],
                    ["U", <>MPC가 최적화하는 control sequence 전체 <InlineMath math="U = [u_0, \ldots, u_{H-1}]"/></>],
                ]}/>}
            />

            <h2>{t("The Receding-Horizon Cost", "Receding-horizon 비용")}</h2>
            <T
                en={<p>
                    The cost of a control sequence is found by rolling it out and summing over the predicted
                    trajectory. It has three terms. MPPI on the next page minimizes the same cost, so the two
                    methods differ only in the optimizer:
                </p>}
                ko={<p>
                    control sequence의 비용은 control sequence를 rollout해 얻은 예측 trajectory를 따라 합산한다. 항은 셋이다. 다음 장의
                    MPPI도 같은 비용을 최소화하므로, 두 방식은 optimizer만 다르다:
                </p>}
            />
            <BlockMath math="J(U) = \sum_{k=1}^{H} \Big[\, w_{\text{goal}}\,\lVert p_k - g \rVert^2 \;+\; w_{\text{obstacle}}\,\max(0,\ d_{\min} - c_k)^2 \;+\; w_{\text{control}}\,(v_{k-1}^2 + \omega_{k-1}^2) \,\Big]"/>
            <T
                en={<Terms items={[
                    ["J(U)", "total cost of the control sequence U, which the optimizer minimizes"],
                    ["p_k", "predicted position (x, y) at step k, from rolling U out through f"],
                    ["g", "the goal position. This MPC heads for the goal directly, with no reference path"],
                    ["c_k", "clearance at p_k: continuous distance to the nearest occupied cell center minus the footprint radius"],
                    ["d_{\\min}", "obstacle activation distance. The penalty is zero once clearance reaches d_{\\min}"],
                    ["v_{k-1},\\ \\omega_{k-1}", "the control that produced step k, penalized to keep the effort small"],
                    ["w_{\\text{goal}},\\ w_{\\text{obstacle}},\\ w_{\\text{control}}", "weights of the three terms"],
                ]}/>}
                ko={<Terms items={[
                    ["J(U)", "control sequence U의 총 비용. optimizer가 최소화하는 대상"],
                    ["p_k", "스텝 k의 예측 위치 (x, y). U를 f로 rollout해 얻는다"],
                    ["g", "goal 위치. 여기서 다루는 MPC는 참조 경로 없이 goal로 직접 향한다"],
                    ["c_k", "p_k의 clearance. 가장 가까운 occupied cell 중심까지의 연속 거리에서 footprint 반경을 뺀 값"],
                    ["d_{\\min}", "장애물 활성화 거리. clearance가 d_{\\min} 이상이면 penalty는 0"],
                    ["v_{k-1},\\ \\omega_{k-1}", "스텝 k를 만든 제어. control effort를 작게 유지하려고 penalty를 준다"],
                    ["w_{\\text{goal}},\\ w_{\\text{obstacle}},\\ w_{\\text{control}}", "세 항의 가중치"],
                ]}/>}
            />
            <T
                en={<p>
                    The goal term is summed over every step, so it pulls the whole predicted path toward the
                    goal, not only its endpoint. The obstacle term is a squared hinge, active only
                    inside <InlineMath math="d_{\min}"/>. It uses the <em>continuous</em> distance to the
                    nearest occupied cell center, not the grid-quantized value a distance transform returns.
                    MPC's gradient here is a finite difference. A clearance that is constant within a grid
                    cell would give a zero gradient there, and obstacle avoidance would stop working.
                </p>}
                ko={<p>
                    goal 항은 매 스텝 합산되므로 끝점뿐 아니라 예측 경로 전체를 goal 쪽으로 당긴다. 장애물
                    항은 제곱 hinge이고 <InlineMath math="d_{\min}"/> 안에서만 활성화된다. clearance는 거리
                    변환이 주는 grid 단위 값이 아니라, 가장 가까운 occupied cell 중심까지의 <em>연속</em>{" "}
                    거리로 잰다. 여기서 MPC의 gradient는 finite difference다. clearance가 셀 안에서 상수라면 그
                    안에서 gradient가 0이 되어 장애물 회피가 동작하지 않는다.
                </p>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<>
                    <ul>
                        <li><strong>Cost: <InlineMath math="O(\text{iterations} \cdot H \cdot 2H)"/> per
                            tick.</strong> Each of the fixed <InlineMath math="\text{iterations}"/> gradient
                            steps builds a central finite-difference gradient over all{" "}
                            <InlineMath math="2H"/> control components, and every perturbation rolls out and
                            scores an <InlineMath math="O(H)"/> trajectory. The finite-difference gradient is
                            simple to implement, but the number of rollouts per tick limits real-time use.</li>
                        <li><strong>No guarantee of the global optimum.</strong> The obstacle term makes{" "}
                            <InlineMath math="J"/> nonconvex. Gradient descent from a warm-started sequence
                            finds a nearby local minimum, which may not be the best control sequence. With a
                            concave or symmetric obstacle it can stay in that minimum.</li>
                        <li><strong>Depends on model accuracy.</strong> The horizon uses the same unicycle
                            model as the simulator, so there is no model mismatch here. On a real robot the
                            predicted arc and the driven arc differ, and optimization alone cannot remove that
                            error.</li>
                        <li><strong>The executed command stays within limits.</strong> Box projection keeps every
                            control inside <InlineMath math="v \in [0, v_{\max}]"/> and{" "}
                            <InlineMath math="|\omega| \le \omega_{\max}"/> during optimization. The forward
                            speed of the executed <InlineMath math="u_0"/> is also acceleration-clamped against
                            the robot's current speed.</li>
                    </ul>
                </>}
                ko={<>
                    <ul>
                        <li><strong>비용: tick당 <InlineMath math="O(\text{iterations} \cdot H \cdot 2H)"/>.</strong>{" "}
                            고정된 <InlineMath math="\text{iterations}"/>회의 gradient step마다{" "}
                            <InlineMath math="2H"/>개 제어 성분 전체의 central finite-difference gradient를
                            구한다. perturbation마다 <InlineMath math="O(H)"/> 길이의 trajectory를 rollout해 비용을 계산한다.
                            finite difference gradient는 구현이 단순하지만, tick당 rollout 수가 많아 실시간 실행의
                            병목이 된다.</li>
                        <li><strong>global optimum을 보장하지 않는다.</strong> 장애물 항 때문에{" "}
                            <InlineMath math="J"/>는 nonconvex다. warm-start된 control sequence에서 시작한 gradient descent는 근처의
                            local minimum을 찾으며, 그것이 최선의 control sequence가 아닐 수 있다. 오목하거나 대칭인 장애물에서
                            local minimum에 갇힐 수 있다.</li>
                        <li><strong>모델의 정확도에 의존한다.</strong> horizon은 시뮬레이터와 같은 unicycle
                            모델로 rollout하므로 여기서는 model mismatch가 없다. 실제 로봇에서는 예측한 arc와 실제로
                            달린 arc가 어긋나고, 이 오차는 최적화만으로 없앨 수 없다.</li>
                        <li><strong>실행 명령은 한계를 넘지 않는다.</strong> box projection이 최적화 내내 모든 제어를{" "}
                            <InlineMath math="v \in [0, v_{\max}]"/>, <InlineMath math="|\omega| \le
                            \omega_{\max}"/> 안에 둔다. 실행되는 <InlineMath math="u_0"/>의 전진 속도는 로봇의
                            현재 속도를 기준으로 가속 한계까지 적용해 clamp한다.</li>
                    </ul>
                </>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    Every tick warm-starts from the previous control sequence, runs a fixed number of projected
                    gradient-descent steps, and takes the command from the first control. Each gradient step
                    perturbs every control component in both directions, rolls out each perturbation, and moves
                    downhill with a per-component clamp and a box projection.
                </p>}
                ko={<p>
                    매 tick 이전 control sequence로 warm-start하고, projected gradient descent를 고정 횟수만큼 돌린 뒤, 첫 제어에서
                    명령을 얻는다. gradient step마다 모든 제어 성분을 양방향으로 perturb해 각각 rollout하고, 성분별
                    clamp와 box projection을 적용해 비용이 줄어드는 방향으로 움직인다.
                </p>}
            />
            <Pseudocode code={`U ← [u_1, ..., u_{H-1}, u_{H-1}]     # 1  warm start: left-shift, duplicate last
for it in 1..iterations:             # 2
    for k in 0..H-1:                 # 3  central finite-difference gradient
        g_v[k]  ← (J(U; v_k+eps) - J(U; v_k-eps)) / (2 eps)
        g_w[k]  ← (J(U; w_k+eps) - J(U; w_k-eps)) / (2 eps)
    for k in 0..H-1:                 # 4  step + clamp + box projection
        v_k ← clamp01(v_k - clamp(alpha g_v[k], max_step_v),  0, v_max)
        w_k ← clampsym(w_k - clamp(alpha g_w[k], max_step_w), omega_max)
traj ← rollout(x_0, U)               # 5
emit(band_updated, traj, J(U))
v0 ← clamp(u_0.v, state.v ± a_max·h) # 6  accel-limit the executed command
v0 ← clamp(v0, 0, v_max);  w0 ← clampsym(u_0.omega, omega_max)
return (v0, w0)                       # 7  execute only u_0`}/>
            <T
                en={<ol>
                    <li>Warm-start from the previous tick's sequence: drop the executed{" "}
                        <InlineMath math="u_0"/>, shift everything left, and duplicate the last control to
                        refill the horizon. A cold start (the first tick, or after a reset) begins
                        with <InlineMath math="H"/> zero controls instead.</li>
                    <li>Run a fixed number of iterations, with no convergence check and no early exit. The
                        amount of work per tick is then constant.</li>
                    <li>Build the gradient by central finite differences: perturb each control component by{" "}
                        <InlineMath math="\pm\,\text{grad\_eps}"/>, roll out and score both, and divide the
                        difference by <InlineMath math="2\,\text{grad\_eps}"/>. This is where the{" "}
                        <em>continuous</em> clearance is needed. A perturbation
                        of <InlineMath math="\text{grad\_eps} \approx 0.02"/> is much smaller than a grid cell,
                        so a cell-quantized obstacle cost would usually be identical at{" "}
                        <InlineMath math="U \pm \text{grad\_eps}"/> and the obstacle gradient would vanish.</li>
                    <li>Step downhill, limiting each component's step to{" "}
                        <InlineMath math="\text{max\_step\_v}"/> or{" "}
                        <InlineMath math="\text{max\_step\_omega}"/> so that one iteration does not move too far.
                        Then project back into the box <InlineMath math="v \in [0, v_{\max}]"/>,{" "}
                        <InlineMath math="|\omega| \le \omega_{\max}"/>.</li>
                    <li>Roll out the optimized sequence once more to record the predicted horizon and its total
                        cost for visualization.</li>
                    <li>Limit the executed speed to what the acceleration limit allows from the current speed,
                        then clamp it to the box. The acceleration limit applies only to the executed command,
                        not to the prediction.</li>
                    <li>Execute only <InlineMath math="u_0"/>. The later controls shape what that first control
                        should be, and serve as the initial guess for the next tick. Following the whole
                        sequence open-loop would lose the main strength of MPC, which is that it re-optimizes
                        from the measured state every tick.</li>
                </ol>}
                ko={<ol>
                    <li>지난 tick의 control sequence로 warm-start한다. 실행한 <InlineMath math="u_0"/>를 버리고 전체를
                        왼쪽으로 시프트한 뒤, 마지막 제어를 복제해 horizon을 채운다. cold start(첫 tick 또는
                        reset 직후)에서는 0 제어 <InlineMath math="H"/>개로 시작한다.</li>
                    <li>수렴 검사나 early termination 없이 고정 횟수만큼 반복한다. 그래서 tick당 계산량이 일정하다.</li>
                    <li>central finite difference로 gradient를 구한다. 각 제어 성분을{" "}
                        <InlineMath math="\pm\,\text{grad\_eps}"/>만큼 perturb해 양쪽을 rollout해 비용을 계산하고, 그
                        차이를 <InlineMath math="2\,\text{grad\_eps}"/>로 나눈다. <em>연속</em> clearance가
                        필요한 곳이 여기다. <InlineMath math="\text{grad\_eps} \approx 0.02"/> 크기의 perturbation은 grid
                        셀보다 훨씬 작다. 셀 단위로 양자화된 장애물 비용은{" "}
                        <InlineMath math="U \pm \text{grad\_eps}"/>에서 대부분 같은 값이 되어 장애물 gradient가
                        사라진다.</li>
                    <li>비용이 줄어드는 방향으로 움직인다. 한 반복에서 너무 크게 움직이지 않도록 각 성분의
                        step을 <InlineMath math="\text{max\_step\_v}"/>와{" "}
                        <InlineMath math="\text{max\_step\_omega}"/>로 제한하고, box{" "}
                        <InlineMath math="v \in [0, v_{\max}]"/>,{" "}
                        <InlineMath math="|\omega| \le \omega_{\max}"/> 안으로 다시 projection한다.</li>
                    <li>최적화된 control sequence를 한 번 더 rollout해, 예측 horizon과 총 비용을 시각화용으로 기록한다.</li>
                    <li>실행 속도를 현재 속도에서 가속 한계로 낼 수 있는 범위로 제한한 뒤 box로 clamp한다. 가속
                        한계는 실행 명령에만 적용되고 예측에는 들어가지 않는다.</li>
                    <li><InlineMath math="u_0"/>만 실행한다. 나머지 제어는 첫 제어를 정하는 데 쓰이고, 다음
                        tick의 초기값이 된다. control sequence 전체를 open loop로 따라가면, 매 tick 측정된 상태에서 다시
                        최적화한다는 MPC의 장점이 사라진다.</li>
                </ol>}
            />

            <Proof title={t(
                "Derivation (why fixed-step descent lowers the cost)",
                "유도 (고정 스텝 하강이 비용을 낮추는 이유)",
            )}>
                <T
                    en={<>
                        <p><strong>Assumptions.</strong></p>
                        <ul>
                            <li><InlineMath math="J"/> has an <InlineMath math="L"/>-Lipschitz gradient:{" "}
                                <InlineMath math="\lVert \nabla J(U') - \nabla J(U) \rVert \le L \lVert U' - U \rVert"/>.</li>
                            <li>The step is a plain gradient step <InlineMath math="U' = U - \alpha\,\nabla J(U)"/>{" "}
                                with <InlineMath math="0 < \alpha \le 1/L"/> (no clamp or box active).</li>
                        </ul>
                        <p>The descent lemma for an <InlineMath math="L"/>-smooth function gives:</p>
                        <BlockMath math="J(U') \le J(U) + \nabla J(U)^\top (U' - U) + \tfrac{L}{2}\lVert U' - U \rVert^2"/>
                        <Terms items={[
                            ["U'", "the sequence after one gradient step"],
                            ["\\nabla J(U)", "the gradient of the cost at U"],
                            ["L", "the Lipschitz constant of the gradient"],
                        ]}/>
                        <p>Substitute <InlineMath math="U' - U = -\alpha\,\nabla J(U)"/>:</p>
                        <BlockMath math="J(U') \le J(U) - \alpha \lVert \nabla J(U) \rVert^2 + \tfrac{L\alpha^2}{2}\lVert \nabla J(U) \rVert^2 = J(U) - \alpha\Big(1 - \tfrac{L\alpha}{2}\Big)\lVert \nabla J(U) \rVert^2"/>
                        <Terms items={[
                            ["\\alpha", "the gradient-descent step size (step_alpha), with 0 < α ≤ 1/L"],
                            ["\\nabla J(U)", "the gradient of the cost at U"],
                        ]}/>
                        <p>With <InlineMath math="\alpha \le 1/L"/> we have{" "}
                            <InlineMath math="1 - \tfrac{L\alpha}{2} \ge \tfrac{1}{2}"/>, hence:</p>
                        <BlockMath math="J(U') \le J(U) - \tfrac{\alpha}{2}\lVert \nabla J(U) \rVert^2"/>
                        <Terms items={[
                            ["J(U')", "the cost after one gradient step"],
                            ["J(U)", "the cost before the step"],
                        ]}/>
                        <p>The right side is <InlineMath math="\le J(U)"/>, with equality only when{" "}
                            <InlineMath math="\nabla J(U) = 0"/>. Each unconstrained step therefore strictly
                            lowers <InlineMath math="J"/> until it reaches a stationary point. Because{" "}
                            <InlineMath math="J"/> is nonconvex, that point need not be the global optimum.</p>
                    </>}
                    ko={<>
                        <p><strong>가정.</strong></p>
                        <ul>
                            <li><InlineMath math="J"/>의 gradient가 <InlineMath math="L"/>-Lipschitz다.{" "}
                                <InlineMath math="\lVert \nabla J(U') - \nabla J(U) \rVert \le L \lVert U' - U \rVert"/>.</li>
                            <li>step은 순수 gradient step <InlineMath math="U' = U - \alpha\,\nabla J(U)"/>이고{" "}
                                <InlineMath math="0 < \alpha \le 1/L"/> (clamp·box 미활성).</li>
                        </ul>
                        <p><InlineMath math="L"/>-smooth 함수의 descent lemma는 다음을 준다:</p>
                        <BlockMath math="J(U') \le J(U) + \nabla J(U)^\top (U' - U) + \tfrac{L}{2}\lVert U' - U \rVert^2"/>
                        <Terms items={[
                            ["U'", "gradient step 한 번 뒤의 control sequence"],
                            ["\\nabla J(U)", "U에서의 비용 gradient"],
                            ["L", "gradient의 Lipschitz 상수"],
                        ]}/>
                        <p><InlineMath math="U' - U = -\alpha\,\nabla J(U)"/>를 대입하면:</p>
                        <BlockMath math="J(U') \le J(U) - \alpha \lVert \nabla J(U) \rVert^2 + \tfrac{L\alpha^2}{2}\lVert \nabla J(U) \rVert^2 = J(U) - \alpha\Big(1 - \tfrac{L\alpha}{2}\Big)\lVert \nabla J(U) \rVert^2"/>
                        <Terms items={[
                            ["\\alpha", "gradient descent step 크기(step_alpha), 0 < α ≤ 1/L"],
                            ["\\nabla J(U)", "U에서의 비용 gradient"],
                        ]}/>
                        <p><InlineMath math="\alpha \le 1/L"/>이면 <InlineMath math="1 - \tfrac{L\alpha}{2}
                            \ge \tfrac{1}{2}"/>이므로:</p>
                        <BlockMath math="J(U') \le J(U) - \tfrac{\alpha}{2}\lVert \nabla J(U) \rVert^2"/>
                        <Terms items={[
                            ["J(U')", "step 한 번 뒤의 비용"],
                            ["J(U)", "step 전의 비용"],
                        ]}/>
                        <p>우변은 <InlineMath math="\le J(U)"/>이고, 등호는 <InlineMath math="\nabla J(U) =
                            0"/>일 때만 성립한다. 따라서 제약이 걸리지 않은 step은 stationary point에 이를 때까지{" "}
                            <InlineMath math="J"/>를 항상 낮춘다. <InlineMath math="J"/>가 nonconvex므로 그 stationary point가
                            global optimum이라는 보장은 없다.</p>
                    </>}
                />
            </Proof>

            <h2>{t("Nonconvexity and Local Minima", "nonconvexity와 local minimum")}</h2>
            <T
                en={<>
                    <p>
                        The obstacle term makes the cost nonconvex, and gradient descent only moves downhill
                        from the current sequence. It cannot find a better route on the far side of a high-cost region in
                        the cost. When a wide obstacle stands directly between the robot and the goal, the
                        robot can stop in front of it, as in the potential-field local minimum. There the
                        forces cancel, and here the gradients of the goal and obstacle terms do.
                    </p>
                    <p>
                        The soft penalty can also stop the robot short of the goal without any obstacle in the
                        way. In the demo below the goal is in the top-right corner, closer to the boundary
                        walls than <InlineMath math="d_{\min}"/>. The robot would fit there, but the obstacle
                        penalty puts the minimum of the cost some distance before the goal. The robot settles
                        near that minimum, outside the goal tolerance, and is reported as stalled. This comes
                        from the cost and not from the optimizer, so MPPI with the same cost has the same
                        problem.
                    </p>
                </>}
                ko={<>
                    <p>
                        장애물 항 때문에 비용이 nonconvex고, gradient descent는 현재 control sequence에서 비용이 줄어드는 쪽으로만
                        움직인다. 비용이 높은 영역 너머에 더 나은 길이 있어도 찾지 못한다. 넓은 장애물이 로봇과
                        goal 사이를 정면으로 막으면 로봇이 그 앞에서 멈출 수 있다. potential field의 local minimum과
                        비슷한 현상이다. 그쪽은 힘이 상쇄되고, 여기서는 goal 항과 장애물 항의 gradient가
                        상쇄된다.
                    </p>
                    <p>
                        soft penalty는 길을 막는 장애물이 없어도 로봇을 goal 앞에서 멈추게 할 수 있다. 아래
                        데모의 goal은 우상단 코너에 있고, 경계 벽까지의 거리가 <InlineMath math="d_{\min}"/>보다
                        가깝다. 로봇이 들어갈 공간은 있지만, 장애물 penalty 때문에 비용의 최소점이 goal보다 앞쪽에
                        생긴다. 로봇은 그 근처에서 goal 허용 오차에 들지 못한 채 멈추고 stall로 판정된다. 원인이
                        optimizer가 아니라 비용에 있으므로, 같은 비용을 쓰는 MPPI에도 같은 문제가 있다.
                    </p>
                </>}
            />
            <MpcNonconvexDemo/>

            <h2>Demo</h2>
            <T
                en={<p>
                    The sandbox below runs MPC live in your browser. The blue line is the predicted horizon,
                    which is re-optimized every tick, and only its first control is executed. A
                    larger <InlineMath math="w_{\text{obstacle}}"/> makes the trajectory bend further away from the
                    blocks. A shorter horizon looks less far ahead.
                </p>}
                ko={<p>
                    아래 sandbox는 브라우저에서 MPC를 실시간으로 실행한다. 파란 선은 매 tick 다시 최적화되는
                    예측 horizon이고, 그중 첫 제어만 실행된다. <InlineMath math="w_{\text{obstacle}}"/>을 올리면
                    trajectory가 블록에서 더 멀리 휜다. horizon을 줄이면 내다보는 거리가 짧아진다.
                </p>}
            />
            <MpcSandbox/>
            <MpcHorizonFigure/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    The implementation below follows the algorithm above: the warm-start shift, the
                    fixed-iteration central finite-difference gradient, the clamped and projected step, and the
                    acceleration-limited first control. The rollout and cost shared with MPPI are in
                    the <code>_rollout</code> module.
                </p>}
                ko={<p>
                    아래 구현은 위 알고리즘의 단계를 따른다. warm-start shift, 고정 반복 central
                    finite-difference gradient, clamp와 projection을 거치는 step, 가속 제한을 적용한 첫 제어 순서다.
                    MPPI와 함께 쓰는 rollout과 비용은 <code>_rollout</code> 모듈에 있다.
                </p>}
            />
            <CodeTabs
                tabs={[
                    {
                        label: "python",
                        lang: "python",
                        files: [
                            {
                                name: "python/navigation/local_planning/predictive/mpc.py",
                                code: mpcPy,
                                href: `${REPO}/python/navigation/local_planning/predictive/mpc.py`,
                            },
                        ],
                    },
                    {
                        label: "c++",
                        lang: "cpp",
                        files: [
                            {
                                name: "cpp/include/navigation/local_planning/predictive/mpc.hpp",
                                code: mpcHpp,
                                href: `${REPO}/cpp/include/navigation/local_planning/predictive/mpc.hpp`,
                            },
                            {
                                name: "cpp/src/local_planning/predictive/mpc.cpp",
                                code: mpcCpp,
                                href: `${REPO}/cpp/src/local_planning/predictive/mpc.cpp`,
                            },
                        ],
                    },
                ]}
                caption={t(
                    "Warm-start shift, fixed-iteration finite-difference gradient descent with box projection, and the acceleration-limited first control, embedded from the repository sources",
                    "warm-start shift, box projection을 적용한 고정 반복 finite difference gradient descent, 가속 제한을 적용한 첫 제어. 저장소 소스를 그대로 불러왔다",
                )}
            />

            <h2>References</h2>
            <ol>
                <li>
                    D. Q. Mayne, J. B. Rawlings, C. V. Rao, P. O. M. Scokaert,{" "}
                    <a href="https://doi.org/10.1016/S0005-1098(99)00214-9" target="_blank" rel="noopener noreferrer">
                        <em>Constrained model predictive control: Stability and optimality</em>
                    </a>, Automatica, vol. 36, no. 6, pp. 789–814, 2000.
                </li>
                <li>
                    G. Klančar, I. Škrjanc,{" "}
                    <a href="https://doi.org/10.1016/j.robot.2007.01.002" target="_blank" rel="noopener noreferrer">
                        <em>Tracking-error model-based predictive control for mobile robots in real time</em>
                    </a>, Robotics and Autonomous Systems, vol. 55, no. 6, pp. 460–469, 2007.
                </li>
            </ol>
        </>
    )
}

export default Mpc
