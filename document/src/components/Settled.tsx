import {useEffect} from "react";

// 배포한 HTML은 본문을 이미 담고 있고(#static), 앱은 그 뒤에서 가려진 채 그려진다. 본문과 같은 Suspense 안에 두면
// 본문이 다 온 뒤에 effect가 돌므로, 그때 둘을 바꾸어 빈 화면이 보이지 않게 한다.
const Settled = () => {
    useEffect(() => {
        document.getElementById("static")?.remove()
        document.getElementById("root")?.classList.remove("waiting")
    }, [])
    return null
}

export default Settled
