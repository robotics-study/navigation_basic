import {defineConfig} from 'vite';


export default defineConfig(({mode, isSsrBuild}) => {
    return {
        base: mode == 'production' ? '/navigation_basic' : '/',
        // CommonJS 묶음은 Node가 이름으로 import하지 못하므로 정적 HTML을 만들 때 함께 번들한다.
        ssr: {noExternal: ['react-katex', 'katex', 'react-konva', 'konva']},
        // konva의 Node용 입구는 canvas 패키지를 요구한다. 정적 HTML에는 그림을 그리지 않으므로 브라우저용을 쓴다.
        resolve: {alias: isSsrBuild ? [{find: /^konva$/, replacement: 'konva/lib/index.js'}] : []},
        build: isSsrBuild ? {copyPublicDir: false} : {},
        server: {
            host: true,
            port: 3000,
            fs: {
                // 알고리즘 페이지가 저장소의 실제 소스(python/, cpp/)를 ?raw 로 import 한다.
                // '..' 은 vite root(document/) 기준 저장소 루트다.
                allow: ['..']
            }
        }
    }
});
