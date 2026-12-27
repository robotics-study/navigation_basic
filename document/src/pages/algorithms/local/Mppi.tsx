import {ReactNode} from "react";
import {T, useTr} from "../../../libs/i18n";
import Terms from "../../../components/math/Terms";
import {BlockMath, InlineMath} from "../../../components/math/Tex";
import MppiSandbox from "../../../components/panels/local/mppi/MppiSandbox";
import MppiTemperatureDemo from "../../../components/panels/local/mppi/MppiTemperatureDemo";
import MppiRolloutFigure from "../../../components/panels/local/mppi/MppiRolloutFigure";
import CodeTabs from "../../../components/CodeTabs";
import Pseudocode from "../../../components/Pseudocode";
import mppiPy from "../../../../../python/navigation/local_planning/predictive/mppi.py?raw";
import mppiHpp from "../../../../../cpp/include/navigation/local_planning/predictive/mppi.hpp?raw";
import mppiCpp from "../../../../../cpp/src/local_planning/predictive/mppi.cpp?raw";

const REPO = "https://github.com/robotics-study/navigation/blob/main"

// 접이식 유도 블록. 다른 알고리즘 페이지와 같은 패턴(본문은 직관, 형식적 전개는 원할 때만 편다).
const Proof = ({title, children}: {title: string; children: ReactNode}) => (
    <details className="border border-border rounded-xl px-4 py-3 my-4 bg-surface">
        <summary className="font-semibold cursor-pointer select-none">{title}</summary>
        <div className="pt-3">{children}</div>
    </details>
)

const Mppi = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    MPC optimizes the control sequence by gradient descent, so it only moves downhill from
                    the current sequence. Model Predictive Path Integral control keeps the control sequence,
                    the motion model, and the cost, and changes only the optimizer. It
                    makes <strong>K noisy copies</strong> of the control sequence and rolls each one out. It
                    then moves the nominal sequence toward the low-cost copies by a softmax-weighted average.
                    No derivative is needed, so the cost may be non-smooth or discontinuous. ROS 2 Nav2
                    includes an implementation, <code>nav2_mppi_controller</code>. The method comes from the
                    path-integral and information-theoretic work of Williams and colleagues.
                </p>}
                ko={<p>
                    MPC는 gradient descent로 control sequence를 최적화하므로 현재 control sequence에서 비용이 줄어드는 쪽으로만
                    움직인다. Model Predictive Path Integral control은 control sequence, motion model, 비용을 그대로 두고
                    최적화 방식만 바꾼다. control sequence에 noise를 더한 <strong>복사본 K개</strong>를 만들어 각각
                    rollout한 뒤, softmax 가중 평균으로 공칭 control sequence를 비용이 낮은 쪽으로 옮긴다. 미분이 필요
                    없으므로 비용이 매끄럽지 않거나 불연속이어도 된다. ROS 2 Nav2에도{" "}
                    <code>nav2_mppi_controller</code>로 구현되어 있다. 이 방법은 Williams 등의 path integral,
                    정보이론 기반 연구에서 나왔다.
                </p>}
            />

            <h2>{t("Sampling Control Sequences", "control sequence의 sampling")}</h2>
            <T
                en={<p>
                    The decision variable is still the control sequence, the prediction is still the unicycle
                    rollout, and the objective is still the three-term cost <InlineMath math="J(U)"/> from the
                    MPC page. The difference is that MPPI draws samples instead of computing a gradient
                    of <InlineMath math="J"/>. Each sample adds Gaussian noise to every control step of the
                    current nominal sequence:
                </p>}
                ko={<p>
                    decision variable은 control sequence, 예측은 unicycle rollout, 목적함수는 MPC 페이지의 세 항짜리 비용{" "}
                    <InlineMath math="J(U)"/>로 모두 같다. 다른 점은 <InlineMath math="J"/>의 gradient를 구하는
                    대신 sample을 뽑는다는 것이다. 각 sample은 현재 공칭 control sequence의 모든 제어 스텝에 Gauss noise를
                    더해 만든다:
                </p>}
            />
            <BlockMath math="V_k = \hat U + \varepsilon_k, \qquad \varepsilon_k[j] \sim \mathcal{N}(0, \Sigma),\quad \Sigma = \operatorname{diag}(\sigma_v^2, \sigma_\omega^2),\quad k = 1, \ldots, K"/>
            <T
                en={<Terms items={[
                    ["\\hat U", "the current nominal control sequence [\\hat u_0, \\ldots, \\hat u_{H-1}], warm-started from last tick"],
                    ["V_k", "the k-th sampled control sequence: the nominal plus noise, then clamped into the box"],
                    ["\\varepsilon_k", "the noise added to sample k, one draw \\varepsilon_k[j] per control step j"],
                    ["\\Sigma", "the noise covariance, diagonal so v and \\omega are perturbed independently"],
                    ["\\sigma_v,\\ \\sigma_\\omega", "the standard deviations of the velocity and turn-rate noise"],
                    ["K", "the number of sampled control sequences drawn each tick"],
                    ["H", "the horizon length: the number of control steps in each sequence"],
                ]}/>}
                ko={<Terms items={[
                    ["\\hat U", "현재 공칭 control sequence [\\hat u_0, \\ldots, \\hat u_{H-1}]. 지난 tick에서 warm-start"],
                    ["V_k", "k번째 sample control sequence. 공칭에 noise를 더한 뒤 box로 clamp한 것"],
                    ["\\varepsilon_k", "sample k에 더한 noise. 제어 스텝 j마다 한 번 뽑은 \\varepsilon_k[j]"],
                    ["\\Sigma", "noise 공분산. 대각이라 v와 \\omega가 독립으로 perturb된다"],
                    ["\\sigma_v,\\ \\sigma_\\omega", "속도·angular velocity noise의 표준편차"],
                    ["K", "매 tick 뽑는 sample control sequence의 수"],
                    ["H", "horizon 길이. 각 control sequence의 제어 스텝 수"],
                ]}/>}
            />
            <T
                en={<p>
                    DWA also samples commands, but each of its candidates is a single{" "}
                    <InlineMath math="(v, \omega)"/> pair taken from a grid, and it picks the best one. MPPI
                    samples whole <InlineMath math="H"/>-step sequences from a Gaussian, which
                    have <InlineMath math="2H"/> dimensions, and combines them by a weighted average.
                </p>}
                ko={<p>
                    DWA도 명령을 sample로 뽑는다. 다만 후보 하나가 grid에서 뽑은{" "}
                    <InlineMath math="(v, \omega)"/> 한 쌍이고, 그중 가장 좋은 것을 고른다. MPPI는{" "}
                    <InlineMath math="H"/>-스텝 control sequence 전체, 즉 <InlineMath math="2H"/>차원 벡터를 Gauss 분포에서
                    뽑아 가중 평균으로 합친다.
                </p>}
            />

            <h2>{t("The Path-Integral Weights", "path integral 가중치")}</h2>
            <T
                en={<p>
                    Each sample is scored by the cost defined on the MPC page:{" "}
                    <InlineMath math="V_k"/> is rolled out through the unicycle model, and the goal, obstacle,
                    and control terms are summed. Call that scalar <InlineMath math="S_k = J(V_k)"/>. The
                    samples are then combined with weights that decrease exponentially with cost:
                </p>}
                ko={<p>
                    각 sample의 비용은 MPC 페이지에서 정의한 비용으로 계산한다. <InlineMath math="V_k"/>를 unicycle
                    모델로 rollout해 goal, obstacle, control 항을 합산하고, 그 값을{" "}
                    <InlineMath math="S_k = J(V_k)"/>라 한다. sample들은 비용이 클수록 지수적으로 작아지는 가중치로
                    합친다:
                </p>}
            />
            <BlockMath math="w_k = \frac{\exp\!\big(-\tfrac{1}{\lambda}(S_k - \beta)\big)}{\sum_{j=1}^{K} \exp\!\big(-\tfrac{1}{\lambda}(S_j - \beta)\big)}, \qquad \hat U \leftarrow \hat U + \sum_{k=1}^{K} w_k\, \varepsilon_k"/>
            <T
                en={<Terms items={[
                    ["S_k", <>the cost of sample k, the same three-term <InlineMath math="J(U)"/> from the MPC page evaluated on <InlineMath math="V_k"/>: goal-distance plus obstacle hinge plus control effort, summed over the horizon</>],
                    ["\\beta", "the minimum cost \\min_k S_k, subtracted for numerical stability. It cancels in the ratio"],
                    ["\\lambda", "the temperature. Small \\lambda concentrates the weights on the cheapest sample, large \\lambda flattens them toward uniform"],
                    ["w_k", "the softmax importance weight of sample k, normalized so \\sum_k w_k = 1"],
                    ["\\varepsilon_k", "the raw noise of sample k. The update uses the weighted average of this noise, not of the clamped samples"],
                    ["\\hat U", "the nominal sequence being updated. It is projected into the box before the first control is executed"],
                ]}/>}
                ko={<Terms items={[
                    ["S_k", <>sample k의 비용. MPC 페이지의 <InlineMath math="J(U)"/>를 <InlineMath math="V_k"/>에 대해 계산한 값으로, goal 거리, obstacle hinge, control 노력을 horizon에 걸쳐 합산한다</>],
                    ["\\beta", "최소 비용 \\min_k S_k. 수치 안정을 위해 빼며 비율에서 상쇄된다"],
                    ["\\lambda", "temperature. 작으면 가중치가 최소비용 sample에 몰리고, 크면 균일하게 퍼진다"],
                    ["w_k", "sample k의 softmax importance weight. \\sum_k w_k = 1로 정규화된다"],
                    ["\\varepsilon_k", "sample k의 원래 noise. 갱신에는 clamp된 sample이 아니라 이 noise의 가중 평균을 쓴다"],
                    ["\\hat U", "갱신되는 공칭 control sequence. 첫 제어를 실행하기 전에 box로 projection한다"],
                ]}/>}
            />
            <T
                en={<p>
                    The temperature <InlineMath math="\lambda"/> determines how strongly the cost affects the
                    update. As <InlineMath math="\lambda \to 0"/> the weights become a hard argmin and the
                    update follows the single cheapest sample. As <InlineMath math="\lambda \to \infty"/> every
                    weight approaches <InlineMath math="1/K"/> and the update becomes a plain average that
                    ignores the cost.
                </p>}
                ko={<p>
                    temperature <InlineMath math="\lambda"/>는 비용이 갱신에 얼마나 강하게 반영되는지를 정한다.{" "}
                    <InlineMath math="\lambda \to 0"/>이면 가중치가 argmin이 되어 최소비용 sample 하나만 따라간다.{" "}
                    <InlineMath math="\lambda \to \infty"/>이면 모든 가중치가 <InlineMath math="1/K"/>에
                    가까워져, 비용을 무시한 단순 평균이 된다.
                </p>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<>
                    <ul>
                        <li><strong>Cost: <InlineMath math="O(K \cdot H)"/> per tick.</strong> Each of the{" "}
                            <InlineMath math="K"/> samples rolls out and scores an <InlineMath math="O(H)"/>{" "}
                            trajectory. There is no inner iteration loop, so one pass of sampling replaces
                            MPC's <InlineMath math="\text{iterations}"/> gradient steps. The rollouts are
                            independent of each other and can run in parallel on a GPU.</li>
                        <li><strong>Derivative-free.</strong> Nothing is differentiated, so the cost can include
                            discontinuous or non-smooth terms that a gradient method cannot handle. The
                            obstacle penalty could even be a step function.</li>
                        <li><strong>Can leave some local optima.</strong> The samples explore a neighborhood of
                            the nominal sequence instead of following one downhill direction. If some sample
                            gets past the barrier and scores well, MPPI can leave a local minimum that traps
                            gradient descent. This is not guaranteed: when no sample reaches the other side, it
                            gets stuck as well.</li>
                        <li><strong>Sensitive to <InlineMath math="K"/>, <InlineMath math="\sigma"/>, and{" "}
                            <InlineMath math="\lambda"/> together.</strong> With too few samples or too little
                            noise, no sample may cover a good way out. With too much noise the average becomes
                            jittery. With the wrong temperature the weights either collapse onto one sample or
                            ignore the cost. Warm-starting the nominal sequence from the previous tick keeps
                            successive plans consistent.</li>
                    </ul>
                </>}
                ko={<>
                    <ul>
                        <li><strong>비용: tick당 <InlineMath math="O(K \cdot H)"/>.</strong>{" "}
                            <InlineMath math="K"/>개 sample마다 <InlineMath math="O(H)"/> 길이의 trajectory를 rollout해 비용을
                            계산한다. 내부 반복 루프가 없어, sampling 한 번이 MPC의{" "}
                            <InlineMath math="\text{iterations}"/>회 gradient step을 대신한다. rollout끼리
                            독립이라 GPU에서 병렬로 돌릴 수 있다.</li>
                        <li><strong>미분이 필요 없다.</strong> gradient 방법이 다루지 못하는 불연속이거나
                            매끄럽지 않은 항도 비용에 넣을 수 있다. 장애물 penalty가 계단 함수여도 된다.</li>
                        <li><strong>일부 local optimum을 벗어날 수 있다.</strong> sample은 한 방향의 내리막을 따르지
                            않고 공칭 control sequence 주변을 탐색한다. 장벽을 넘어 비용이 낮은 sample이 나오면, gradient descent가
                            갇히는 local minimum을 벗어날 수 있다. 보장되는 것은 아니다. 반대편에 닿는 sample이 없으면
                            MPPI도 갇힌다.</li>
                        <li><strong><InlineMath math="K"/>, <InlineMath math="\sigma"/>,{" "}
                            <InlineMath math="\lambda"/>에 함께 민감하다.</strong> sample이 너무 적거나 noise가
                            너무 작으면 빠져나갈 길을 덮는 sample이 나오지 않을 수 있다. noise가 너무 크면 평균이
                            떨린다. temperature가 맞지 않으면 가중치가 sample 하나에 몰리거나 비용을 무시하게 된다. 공칭
                            control sequence를 지난 tick에서 warm-start하면 연속한 계획이 일관되게 유지된다.</li>
                    </ul>
                </>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    Every tick warm-starts the nominal sequence, draws <InlineMath math="K"/> Gaussian-perturbed
                    samples, and computes the cost and softmax weight of each. It then updates the nominal
                    sequence by the weighted average of the noise and executes only its first control.
                </p>}
                ko={<p>
                    매 tick 공칭 control sequence를 warm-start하고, Gauss noise를 더한 sample{" "}
                    <InlineMath math="K"/>개를 뽑아 각각의 비용과 softmax 가중치를 구한다. noise의 가중
                    평균으로 공칭 control sequence를 갱신한 뒤 첫 제어만 실행한다.
                </p>}
            />
            <Pseudocode code={`Û ← [û_1, ..., û_{H-1}, û_{H-1}]        # 1  warm start: left-shift, duplicate last
for k in 1..K:                          # 2  sample K perturbed sequences
    for j in 0..H-1:
        eps_k[j] ← (gauss()·sigma_v, gauss()·sigma_omega)   # 3  Box-Muller noise
        V_k[j]   ← clamp(Û_j + eps_k[j], box)
    S_k ← J(rollout(x_0, V_k))           # 4  same cost as MPC
beta ← min_k S_k                         # 5  numerical-stability baseline
w_k  ← exp(-(S_k - beta)/lambda);  w_k ← w_k / Σ_j w_j       # 6  softmax weights
for j in 0..H-1:                         # 7  weighted-average update
    Û_j ← clamp(Û_j + Σ_k w_k·eps_k[j], box)
v0 ← clamp(Û_0.v, state.v ± a_max·h)     # 8  accel-limit the executed command
return (clamp(v0,0,v_max), clampsym(Û_0.omega, omega_max))  # 9  execute only û_0`}/>
            <T
                en={<ol>
                    <li>Warm-start the nominal sequence as MPC does: drop the executed control, shift left, and
                        duplicate the last one. A cold start begins with <InlineMath math="H"/> zero
                        controls.</li>
                    <li>Draw <InlineMath math="K"/> samples, each perturbing the whole{" "}
                        <InlineMath math="H"/>-step sequence.</li>
                    <li>Generate the Gaussian noise with the Box–Muller transform, which turns two uniform
                        random numbers into two independent standard normals. With a fixed seed the same noise
                        is reproduced.</li>
                    <li>Roll each sample out and score it with the same cost <InlineMath math="J"/> as on the
                        MPC page.</li>
                    <li><strong>Avoiding underflow:</strong> find{" "}
                        <InlineMath math="\beta = \min_k S_k"/>, to be subtracted before exponentiating. Costs
                        can be in the hundreds or thousands. Applying <InlineMath math="\exp(-S_k/\lambda)"/> to
                        a raw cost of a few thousand underflows every weight to zero, and the normalization
                        becomes <InlineMath math="0/0"/>. With the shift, the cheapest sample sits
                        at <InlineMath math="\exp(0) = 1"/>, so the normalizer is at least one. The shift
                        cancels in the ratio.</li>
                    <li>Form the normalized softmax weights.</li>
                    <li>Update the nominal sequence by the weighted average of the <em>raw noise</em>, then
                        project it into the box.</li>
                    <li>Limit the executed speed to what the acceleration limit allows from the current speed,
                        then clamp it to the box, as MPC does for its first control.</li>
                    <li>Execute only <InlineMath math="\hat u_0"/>. As in MPC, the rest of the sequence becomes
                        the initial guess for the next tick.</li>
                </ol>}
                ko={<ol>
                    <li>MPC와 같은 방식으로 공칭 control sequence를 warm-start한다. 실행한 제어를 버리고 왼쪽으로 시프트한
                        뒤 마지막 제어를 복제한다. cold start에서는 0 제어 <InlineMath math="H"/>개로
                        시작한다.</li>
                    <li>sample <InlineMath math="K"/>개를 뽑는다. sample마다 <InlineMath math="H"/>-스텝 control sequence
                        전체를 perturb한다.</li>
                    <li>Gauss noise는 Box–Muller 변환으로 만든다. 균등 난수 두 개를 서로 독립인 표준정규 난수
                        두 개로 바꾸는 방법이다. seed를 고정하면 같은 noise가 재현된다.</li>
                    <li>각 sample을 rollout해 MPC 페이지와 같은 비용 <InlineMath math="J"/>를 계산한다.</li>
                    <li><strong>underflow 방지.</strong> 지수를 취하기 전에 뺄{" "}
                        <InlineMath math="\beta = \min_k S_k"/>를 구한다. 비용은 수백에서 수천까지 커질 수 있다.
                        수천인 비용에 그대로 <InlineMath math="\exp(-S_k/\lambda)"/>를 취하면 모든 가중치가
                        0으로 underflow해 정규화가 <InlineMath math="0/0"/>이 된다. <InlineMath math="\beta"/>를
                        빼면 최소비용 sample이 <InlineMath math="\exp(0) = 1"/>이 되어 정규화항이 1 이상이고, 뺀
                        값은 비율에서 상쇄된다.</li>
                    <li>정규화된 softmax 가중치를 만든다.</li>
                    <li>공칭 control sequence를 <em>원래 noise</em>의 가중 평균만큼 옮긴 뒤 box로 projection한다.</li>
                    <li>MPC의 첫 제어와 같이, 실행 속도를 현재 속도에서 가속 한계로 낼 수 있는 범위로 제한한 뒤
                        box로 clamp한다.</li>
                    <li><InlineMath math="\hat u_0"/>만 실행한다. MPC처럼 나머지 control sequence는 다음 tick의 초기값이
                        된다.</li>
                </ol>}
            />

            <Proof title={t(
                "Derivation (the information-theoretic weight)",
                "유도 (정보이론 가중치)",
            )}>
                <T
                    en={<>
                        <p><strong>Assumptions.</strong></p>
                        <ul>
                            <li>Sampling from the nominal sequence induces a base distribution{" "}
                                <InlineMath math="p(V)"/> over control sequences (Gaussian, centered at{" "}
                                <InlineMath math="\hat U"/>).</li>
                            <li>We seek the distribution <InlineMath math="q(V)"/> that minimizes the expected
                                cost plus a penalty for moving away from <InlineMath math="p"/>:</li>
                        </ul>
                        <BlockMath math="q^\star = \arg\min_q\ \mathbb{E}_q[S(V)] + \lambda\, D_{\mathrm{KL}}(q \,\Vert\, p)"/>
                        <Terms items={[
                            ["q(V)", "the distribution over control sequences we are solving for"],
                            ["S(V)", "the rollout cost of sequence V (the same J evaluated on V)"],
                            ["D_{\\mathrm{KL}}(q \\Vert p)", "the KL divergence penalizing q for straying from the sampling base p"],
                            ["\\lambda", "the temperature, which weights the KL penalty against the cost"],
                        ]}/>
                        <p>This free-energy objective has a known closed-form minimizer (the Gibbs
                            distribution):</p>
                        <BlockMath math="q^\star(V) = \frac{1}{Z}\, p(V)\, \exp\!\Big(-\tfrac{1}{\lambda} S(V)\Big), \qquad Z = \int p(V)\, \exp\!\Big(-\tfrac{1}{\lambda} S(V)\Big)\, dV"/>
                        <Terms items={[
                            ["q^\\star(V)", "the optimal reweighting of the base distribution p"],
                            ["Z", "the normalizing constant (partition function)"],
                        ]}/>
                        <p>The optimal control is the mean of <InlineMath math="q^\star"/>. Estimate that mean
                            from <InlineMath math="K"/> Monte-Carlo samples <InlineMath math="V_k \sim p"/>,
                            ignoring the box clamp. The <InlineMath math="p(V)"/> factor is already accounted
                            for by the sampling, so the importance weight of each sample is its normalized
                            exponential cost:</p>
                        <BlockMath math="w_k = \frac{\exp(-S_k/\lambda)}{\sum_j \exp(-S_j/\lambda)}, \qquad \mathbb{E}_{q^\star}[V] \approx \sum_k w_k\, V_k"/>
                        <Terms items={[
                            ["w_k", "the Monte-Carlo importance weight of sample k, equal to the softmax weight above"],
                            ["V_k", "sample k, drawn from the base distribution p"],
                        ]}/>
                        <p>Subtracting <InlineMath math="\beta = \min_k S_k"/> from every cost multiplies the
                            numerator and denominator by <InlineMath math="\exp(\beta/\lambda)"/> and leaves{" "}
                            <InlineMath math="w_k"/> unchanged, so the baseline can be used freely for numerical
                            stability. The softmax weighted average is therefore a Monte-Carlo estimate of the
                            optimal control under the free-energy objective.</p>
                    </>}
                    ko={<>
                        <p><strong>가정.</strong></p>
                        <ul>
                            <li>공칭 control sequence 주변에서 sample을 뽑으면 control sequence의 base 분포{" "}
                                <InlineMath math="p(V)"/>가 정해진다. <InlineMath math="\hat U"/>를 중심으로 한
                                Gauss 분포다.</li>
                            <li>기대 비용에 <InlineMath math="p"/>에서 멀어지는 정도에 대한 penalty를 더한 값을
                                최소화하는 분포 <InlineMath math="q(V)"/>를 찾는다:</li>
                        </ul>
                        <BlockMath math="q^\star = \arg\min_q\ \mathbb{E}_q[S(V)] + \lambda\, D_{\mathrm{KL}}(q \,\Vert\, p)"/>
                        <Terms items={[
                            ["q(V)", "구하려는 control sequence의 분포"],
                            ["S(V)", "control sequence V의 rollout 비용(J를 V에 대해 계산한 값)"],
                            ["D_{\\mathrm{KL}}(q \\Vert p)", "q가 base 분포 p에서 벗어난 정도에 penalty를 주는 KL divergence"],
                            ["\\lambda", "temperature. 비용에 대한 KL penalty의 비중을 정한다"],
                        ]}/>
                        <p>이 free energy 목적함수는 알려진 closed form 최소해(Gibbs 분포)를 갖는다:</p>
                        <BlockMath math="q^\star(V) = \frac{1}{Z}\, p(V)\, \exp\!\Big(-\tfrac{1}{\lambda} S(V)\Big), \qquad Z = \int p(V)\, \exp\!\Big(-\tfrac{1}{\lambda} S(V)\Big)\, dV"/>
                        <Terms items={[
                            ["q^\\star(V)", "base 분포 p를 비용에 따라 다시 가중한 최적 분포"],
                            ["Z", "정규화 상수(partition function)"],
                        ]}/>
                        <p>최적 제어는 <InlineMath math="q^\star"/>의 평균이다. box clamp는 무시하고, 이 평균을{" "}
                            <InlineMath math="K"/>개의 Monte Carlo sample <InlineMath math="V_k \sim p"/>로 추정한다.{" "}
                            <InlineMath math="p(V)"/> 인자는 sample을 뽑는 과정에 이미 반영되므로, 각 sample의
                            importance weight는 지수 비용을 정규화한 값이다:</p>
                        <BlockMath math="w_k = \frac{\exp(-S_k/\lambda)}{\sum_j \exp(-S_j/\lambda)}, \qquad \mathbb{E}_{q^\star}[V] \approx \sum_k w_k\, V_k"/>
                        <Terms items={[
                            ["w_k", "sample k의 Monte Carlo importance weight. 위의 softmax 가중치와 같다"],
                            ["V_k", "base 분포 p에서 뽑은 sample k"],
                        ]}/>
                        <p>모든 비용에서 <InlineMath math="\beta = \min_k S_k"/>를 빼면 분자와 분모에{" "}
                            <InlineMath math="\exp(\beta/\lambda)"/>가 똑같이 곱해져 <InlineMath math="w_k"/>는
                            변하지 않는다. 그래서 수치 안정을 위해 baseline을 빼도 된다. 따라서 softmax 가중
                            평균은 free energy 목적함수에서 최적 제어의 Monte Carlo 추정이다.</p>
                    </>}
                />
            </Proof>

            <h2>{t("Sensitivity to the Temperature", "temperature λ의 영향")}</h2>
            <T
                en={<p>
                    MPPI fails when the temperature is badly chosen. A useful diagnostic is the{" "}
                    <strong>effective sample size</strong>{" "}
                    <InlineMath math="N_{\text{eff}} = (\sum_k w_k)^2 / \sum_k w_k^2"/>, which measures how many
                    samples carry meaningful weight. If <InlineMath math="\lambda"/> is too low,{" "}
                    <InlineMath math="N_{\text{eff}}"/> drops toward 1 and the update depends on a single
                    sample, so its variance is high. If <InlineMath math="\lambda"/> is too high,{" "}
                    <InlineMath math="N_{\text{eff}}"/> rises toward <InlineMath math="K"/>, but the weights no
                    longer separate good sequences from bad ones. In the demo below the robot still reaches the
                    goal at <InlineMath math="\lambda = 0.1"/>, although{" "}
                    <InlineMath math="N_{\text{eff}}"/> is close to 1. At <InlineMath math="\lambda = 5"/> it
                    slows down and stalls just short of the goal.
                </p>}
                ko={<p>
                    temperature를 잘못 고르면 MPPI가 제대로 동작하지 않는다. 이를 진단하는 지표가{" "}
                    <strong>effective sample size</strong>{" "}
                    <InlineMath math="N_{\text{eff}} = (\sum_k w_k)^2 / \sum_k w_k^2"/>다. 의미 있는 가중치를 가진
                    sample이 몇 개인지를 나타낸다. <InlineMath math="\lambda"/>가 너무 작으면{" "}
                    <InlineMath math="N_{\text{eff}}"/>가 1에 가까워지고, 갱신이 sample 하나에 좌우되어 분산이
                    커진다. <InlineMath math="\lambda"/>가 너무 크면 <InlineMath math="N_{\text{eff}}"/>가{" "}
                    <InlineMath math="K"/>에 가까워지지만, 가중치가 좋은 control sequence와 나쁜 control sequence를 구분하지 못한다.
                    아래 데모에서 <InlineMath math="\lambda = 0.1"/>이면{" "}
                    <InlineMath math="N_{\text{eff}}"/>가 1에 가까운데도 로봇이 goal에 도달한다.{" "}
                    <InlineMath math="\lambda = 5"/>에서는 느려지다가 goal 바로 앞에서 멈춘다.
                </p>}
            />
            <MppiTemperatureDemo/>

            <h2>Demo</h2>
            <T
                en={<p>
                    The sandbox below runs MPPI live in your browser. The faint fan is the{" "}
                    <InlineMath math="K"/> rollouts sampled this tick. The blue line is the nominal sequence
                    after the softmax-weighted update, and only its first control is executed. Try
                    raising <InlineMath math="\lambda"/>, so that the cost has less influence on the plan, or
                    raising <InlineMath math="\sigma_v"/>, so that the fan spreads out.
                </p>}
                ko={<p>
                    아래 sandbox는 브라우저에서 MPPI를 실시간으로 실행한다. 옅은 부채꼴은 이번 tick에 뽑은{" "}
                    <InlineMath math="K"/>개의 rollout이다. 파란 선은 softmax 가중 평균으로 갱신한 공칭
                    control sequence고, 그중 첫 제어만 실행된다. <InlineMath math="\lambda"/>를 올리면 계획에 비용이 덜
                    반영되고, <InlineMath math="\sigma_v"/>를 올리면 부채꼴이 넓게 퍼진다.
                </p>}
            />
            <MppiSandbox/>
            <MppiRolloutFigure/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    The implementation below follows the algorithm above: the warm-start shift, the Box–Muller
                    sampling, the baseline-shifted softmax, the weighted-average update, and the
                    acceleration-limited first control. The rollout and cost shared with MPC are in
                    the <code>_rollout</code> module.
                </p>}
                ko={<p>
                    아래 구현은 위 알고리즘의 단계를 따른다. warm-start shift, Box–Muller sampling,
                    baseline을 뺀 softmax, 가중 평균 갱신, 가속 제한을 적용한 첫 제어 순서다. MPC와 함께 쓰는
                    rollout과 비용은 <code>_rollout</code> 모듈에 있다.
                </p>}
            />
            <CodeTabs
                tabs={[
                    {
                        label: "python",
                        lang: "python",
                        files: [
                            {
                                name: "python/navigation/local_planning/predictive/mppi.py",
                                code: mppiPy,
                                href: `${REPO}/python/navigation/local_planning/predictive/mppi.py`,
                            },
                        ],
                    },
                    {
                        label: "c++",
                        lang: "cpp",
                        files: [
                            {
                                name: "cpp/include/navigation/local_planning/predictive/mppi.hpp",
                                code: mppiHpp,
                                href: `${REPO}/cpp/include/navigation/local_planning/predictive/mppi.hpp`,
                            },
                            {
                                name: "cpp/src/local_planning/predictive/mppi.cpp",
                                code: mppiCpp,
                                href: `${REPO}/cpp/src/local_planning/predictive/mppi.cpp`,
                            },
                        ],
                    },
                ]}
                caption={t(
                    "Box–Muller sampling, baseline-shifted softmax weights, and the weighted-average update, embedded from the repository sources",
                    "Box–Muller sampling, baseline을 뺀 softmax 가중치, 가중 평균 갱신. 저장소 소스를 그대로 불러왔다",
                )}
            />

            <h2>References</h2>
            <ol>
                <li>
                    G. Williams, A. Aldrich, E. A. Theodorou,{" "}
                    <a href="https://doi.org/10.1109/ICRA.2016.7487277" target="_blank" rel="noopener noreferrer">
                        <em>Aggressive driving with model predictive path integral control</em>
                    </a>, 2016 IEEE International Conference on Robotics and Automation (ICRA), pp. 1433–1440.
                </li>
                <li>
                    G. Williams, N. Wagener, B. Goldfain, P. Drews, J. M. Rehg, B. Boots, E. A. Theodorou,{" "}
                    <a href="https://doi.org/10.1109/ICRA.2017.7989202" target="_blank" rel="noopener noreferrer">
                        <em>Information theoretic MPC for model-based reinforcement learning</em>
                    </a>, 2017 IEEE International Conference on Robotics and Automation (ICRA), pp. 1714–1721.
                </li>
                <li>
                    G. Williams, P. Drews, B. Goldfain, J. M. Rehg, E. A. Theodorou,{" "}
                    <a href="https://doi.org/10.1109/TRO.2018.2865891" target="_blank" rel="noopener noreferrer">
                        <em>Information-Theoretic Model Predictive Control: Theory and Applications to Autonomous Driving</em>
                    </a>, IEEE Transactions on Robotics, vol. 34, no. 6, pp. 1603–1622, 2018.
                </li>
            </ol>
        </>
    )
}

export default Mppi
