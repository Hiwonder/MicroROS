<template>
  <v-container max-width="600">
    <div class="d-flex justify-start my-2">
      <v-btn href="/" variant="tonal" size="small" prepend-icon="mdi-arrow-left">
        {{ isEn ? 'Back to Setup' : '返回配网' }}
      </v-btn>
    </div>

    <CameraCard v-for="(item, index) of mainStore.clientCameras" :key="index" :cam-num="index" />
  </v-container>

  <v-dialog v-model="webRequestErr" persistent>
    <div class="mx-auto my-auto text-center font-large">
      Web Request Error <br>
      Please Refresh This Page
    </div>
  </v-dialog>
</template>

<script lang="ts" setup>
import { ref } from 'vue';

import { useMainStore } from '@/store/mainstore';
import CameraCard from '@/components/CameraCard.vue';

const mainStore = useMainStore()

const webRequestErr = ref<boolean>(false)

// 与配网页同步语言：优先读 localStorage，其次浏览器语言。 / Sync language with the provisioning page.
const isEn = ref<boolean>(false)

function detectLanguage(): boolean {
  try {
    const saved = localStorage.getItem('lang')
    if (saved === 'zh-CN') return false
    if (saved === 'en-US') return true
  } catch (e) {
    // localStorage 不可用（如隐私模式）时忽略。
  }
  return (navigator.language || '').toLowerCase().startsWith('en')
}

onBeforeMount(() => {
  isEn.value = detectLanguage()
  mainStore.updateCameraStatus();
})
</script>

<style lang="css" scoped>
.text-center {
  text-align: center;
}

.font-large {
  font-size: large;
}
</style>