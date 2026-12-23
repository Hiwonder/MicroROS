import { createRouter, createWebHistory } from 'vue-router'
import index from '@/pages/index.vue'

const router = createRouter({
  history: createWebHistory(import.meta.env.BASE_URL),
  routes: [
    { path: '/', component: index},
    // 图传前端被挂在 /video_page 下，而非根路径，需兜底匹配任意路径，
    // 否则 history 模式下 /video_page 无路由命中，router-view 为空 → 黑屏。
    { path: '/:pathMatch(.*)*', component: index },
  ],
})


export default router
