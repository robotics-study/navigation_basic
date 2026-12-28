// 손으로 따라가는 예제용 정적 grid 그림. 셀 (r, c)의 중심은 (c + 0.5, r + 0.5)이고
// 좌표는 저장소의 row/col 규약과 같다 (row가 아래로 증가). 색은 CSS 변수라 테마를 따라간다.
export interface GridPolyline {
    // (x, y) 꼭짓점. x는 col 방향, y는 row 방향이며 grid corner는 정수 좌표다.
    points: Array<[number, number]>;
    label: string;
    tone: "accent" | "accent2" | "path" | "muted";
    dashed?: boolean;
}

interface ExampleGridProps {
    // 행마다 한 줄. "#"은 blocked, "."은 free.
    rows: string[];
    start: [number, number];
    goal: [number, number];
    polylines?: GridPolyline[];
    // 셀 안에 적는 글자. key는 "row,col".
    cellText?: Record<string, string>;
    caption: string;
}

const TONE: Record<GridPolyline["tone"], string> = {
    accent: "var(--accent)",
    accent2: "var(--accent-2)",
    path: "#e0533d",
    muted: "var(--muted)",
}

const U = 44  // 셀 한 칸의 viewBox 크기
const M = 18  // row/col 번호 여백

const ExampleGrid = ({rows, start, goal, polylines = [], cellText = {}, caption}: ExampleGridProps) => {
    const h = rows.length
    const w = rows[0].length
    const px = (x: number) => M + x * U
    const mark = ([r, c]: [number, number], text: string) => (
        <g>
            <circle cx={px(c + 0.5)} cy={px(r + 0.5)} r={U * 0.24} fill="var(--bg)" stroke="var(--text)" strokeWidth={1.5}/>
            <text x={px(c + 0.5)} y={px(r + 0.5)} textAnchor="middle" dominantBaseline="central"
                  fontSize={13} fontWeight={700} fill="var(--text)">{text}</text>
        </g>
    )
    return (
        <figure className="my-5 mx-0 flex flex-col items-center gap-2">
            <svg viewBox={`0 0 ${w * U + 2 * M} ${h * U + 2 * M}`} role="img" aria-label={caption}
                 style={{width: "100%", maxWidth: w * U + 2 * M}}>
                {rows.map((row, r) => row.split("").map((ch, c) => (
                    <rect key={`${r},${c}`} x={px(c)} y={px(r)} width={U} height={U}
                          fill={ch === "#" ? "var(--muted)" : "var(--surface)"} stroke="var(--border)"/>
                )))}
                {rows.map((_, r) => (
                    <text key={r} x={M / 2} y={px(r + 0.5)} textAnchor="middle" dominantBaseline="central"
                          fontSize={10} fill="var(--muted)">{r}</text>
                ))}
                {rows[0].split("").map((_, c) => (
                    <text key={c} x={px(c + 0.5)} y={M / 2} textAnchor="middle" dominantBaseline="central"
                          fontSize={10} fill="var(--muted)">{c}</text>
                ))}
                {polylines.map((p) => (
                    <polyline key={p.label} points={p.points.map(([x, y]) => `${px(x)},${px(y)}`).join(" ")}
                              fill="none" stroke={TONE[p.tone]} strokeWidth={2.5} strokeLinejoin="round"
                              strokeDasharray={p.dashed ? "6 5" : undefined}/>
                ))}
                {Object.entries(cellText).map(([key, text]) => {
                    const [r, c] = key.split(",").map(Number)
                    return (
                        <text key={key} x={px(c + 0.5)} y={px(r + 0.86)} textAnchor="middle"
                              dominantBaseline="central" fontSize={10} fill="var(--text)">{text}</text>
                    )
                })}
                {mark(start, "S")}
                {mark(goal, "G")}
            </svg>
            {polylines.length > 0 && (
                <div className="flex flex-wrap justify-center gap-x-4 gap-y-1 text-xs text-muted">
                    {polylines.map((p) => (
                        <span key={p.label} className="inline-flex items-center gap-1.5">
                            <svg width="22" height="6" aria-hidden="true">
                                <line x1="0" y1="3" x2="22" y2="3" stroke={TONE[p.tone]} strokeWidth="2.5"
                                      strokeDasharray={p.dashed ? "6 5" : undefined}/>
                            </svg>
                            {p.label}
                        </span>
                    ))}
                </div>
            )}
            <figcaption className="text-xs text-muted text-center">{caption}</figcaption>
        </figure>
    )
}

export default ExampleGrid
