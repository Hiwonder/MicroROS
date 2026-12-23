<template>
  <v-card class="mb-3">
    <v-img :src="imgSrc" :aspect-ratio="camera.currentResolution.width / camera.currentResolution.height" cover
      :id="`cam-${props.camNum}-v-img`">
      <template #placeholder>
        <div class="d-flex align-center justify-center fill-height">
          <v-progress-circular color="grey-lighten-4" indeterminate />
        </div>
      </template>
      <template #error>
        <div class="d-flex align-center justify-center fill-height">
          <div style="height: 100px;" class="d-flex flex-column">
            <div class="my-auto" style="font-size: larger; font-weight: bold;">
              Something went wrong
            </div>
            <div class="mx-auto" style="font-size: smaller; opacity: 70%;">
              Retrying in 3 seconds...
            </div>
          </div>
        </div>
      </template>
    </v-img>
    <div class="d-flex justify-space-between align-center my-2 mx-3">
      <div>
        <div style="font-weight: bold; font-size: larger;">
          {{ camera.name && camera.name.length > 0 ? camera.name : `Camera #${camera.index}` }}
        </div>
        <div style="font-size: smaller; opacity: 70%;">
          {{ camera.currentImageFormatDescription }} @ {{ camera.currentFrameRate }} fps
          <span v-if="camera.currentQuality">
            (Quality: {{ camera.currentQuality }})
          </span>
        </div>
      </div>
      <div class="d-flex">
        <v-btn variant="tonal" @click="settingsDialog = true" :icon="mdiCog" class="mr-1" aria-label="Settings" />
        <v-btn variant="tonal" @click="captureFrame" :icon="mdiCameraOutline" class="mr-1"
          aria-label="Download Frame" />
        <v-btn variant="tonal" @click="captureRawFrame" :icon="mdiRaw" class="mr-1"
          aria-label="Download Raw Image (BIN)" />
      </div>
    </div>
  </v-card>

  <v-dialog v-model="settingsDialog" max-width="500">
    <v-card>
      <v-card-title :prepend-icon="mdiCog">
        Camera Settings
      </v-card-title>
      <v-card-text>
        <v-select v-model="selectedImageFormatId" :items="camera.imageFormats" item-title="description" item-value="id"
          :disabled="settingsSaving" label="Image Format" />
        <v-slider v-model="selectedQuality" v-if="selectedFormat?.quality" :min="selectedFormat?.quality.min ?? 80"
          :max="selectedFormat?.quality.max ?? 95" :step="selectedFormat?.quality.step ?? 1" :disabled="settingsSaving"
          label="Quality">
          <template #append>
            {{ selectedQuality }}
          </template>
        </v-slider>
        <div v-else class="text-center mb-4">This image format may not support quality settings</div>
        <v-row>
          <v-col cols="9">
            <v-btn variant="tonal" @click="saveSettings" width="100%" :loading="settingsSaving">Save</v-btn>
          </v-col>
          <v-col cols="3">
            <v-btn variant="tonal" @click="settingsDialog = false" color="error" width="100%"
              :disabled="settingsSaving">Cancel</v-btn>
          </v-col>
        </v-row>
      </v-card-text>
    </v-card>
  </v-dialog>

  <v-snackbar v-model="saveStatusSnackbar" :timeout="2000" color="success">
    {{ saveStatusSnackbarText }}
  </v-snackbar>
</template>

<script setup lang="ts">
import { ref } from 'vue'
import { mdiCameraOutline, mdiRaw, mdiCog } from '@mdi/js';
import { useMainStore } from '@/store/mainstore';

const LOADING_IMAGE_SRC = "/loading.jpg"
const RECONNECT_DELAY_MS = 500
const MAX_BUFFERED_BYTES = 512 * 1024

const mainStore = useMainStore()

const props = defineProps<{
  camNum: number,
}>()

const camera = computed(() => mainStore.clientCameras[props.camNum])

const imgSrc = ref<string>(LOADING_IMAGE_SRC)
const settingsDialog = ref<boolean>(false)
const selectedImageFormatId = ref<number | string>(camera.value.currentImageFormat)
const selectedQuality = ref<number>(camera.value.currentQuality ?? 80)
const settingsSaving = ref<boolean>(false)
const saveStatusSnackbar = ref<boolean>(false)
const saveStatusSnackbarText = ref<string>("")

let streamAbortController: AbortController | null = null
let reconnectTimeout: ReturnType<typeof setTimeout> | null = null
let currentObjectUrl: string | null = null
let destroyed = false

const selectedFormat = computed(() => {
  return camera.value.imageFormats.find(format => format.id === selectedImageFormatId.value)
})

const realCameraUrl = computed(() => {
  let port: number | null = null;
  let path: string | null = null;

  if (camera.value.src.startsWith(':')) {
    const [, portStr, pathStr] = camera.value.src.split(/[:\/]/);
    port = Number(portStr);
    path = pathStr;

    const realUrl = new URL(path, location.href);
    realUrl.port = port.toString();
    return realUrl.toString();
  } else {
    path = camera.value.src;
    return new URL(path, location.href).toString();
  }
})

/* ---------- MJPEG 流处理 ---------- */

function concatUint8(a: Uint8Array, b: Uint8Array): Uint8Array {
  const c = new Uint8Array(a.length + b.length)
  c.set(a, 0)
  c.set(b, a.length)
  return c
}

// 在字节数组中查找一个 ASCII 串，返回首次出现的下标；找不到返回 -1
function findAscii(haystack: Uint8Array, needle: string, from: number): number {
  const n = needle.length
  outer: for (let i = from; i + n <= haystack.length; i++) {
    for (let j = 0; j < n; j++) {
      if (haystack[i + j] !== needle.charCodeAt(j)) continue outer
    }
    return i
  }
  return -1
}

function getBoundary(contentType: string | null): string | null {
  if (!contentType) return null
  const m = /boundary=("?)([^";\s]+)\1/i.exec(contentType)
  return m ? m[2] : null
}

function showLoading() {
  imgSrc.value = LOADING_IMAGE_SRC
  if (currentObjectUrl) {
    URL.revokeObjectURL(currentObjectUrl)
    currentObjectUrl = null
  }
}

function setFrame(jpeg: Uint8Array) {
  const url = URL.createObjectURL(new Blob([jpeg], { type: 'image/jpeg' }))
  imgSrc.value = url
  if (currentObjectUrl) URL.revokeObjectURL(currentObjectUrl)
  currentObjectUrl = url
}

function stopStream() {
  if (streamAbortController) {
    streamAbortController.abort()
    streamAbortController = null
  }
}

// 拉取 /stream，解析 multipart，逐帧喂给 <img>；流结束/出错后自动重连
async function runStream(showLoadingOnStart: boolean) {
  if (destroyed) return
  stopStream()
  if (reconnectTimeout) {
    clearTimeout(reconnectTimeout)
    reconnectTimeout = null
  }

  const ac = new AbortController()
  streamAbortController = ac
  if (showLoadingOnStart) showLoading()

  try {
    const res = await fetch(realCameraUrl.value, { signal: ac.signal })
    if (!res.ok || !res.body) throw new Error(`stream HTTP ${res.status}`)

    const boundary = getBoundary(res.headers.get('content-type'))
    if (!boundary) throw new Error('missing multipart boundary')

    const reader = res.body.getReader()
    const delim = `--${boundary}`
    let buffer = new Uint8Array(0)

    while (true) {
      // 把当前缓冲区里能完整解析出来的帧全部解出来
      let progressed = true
      while (progressed) {
        progressed = false

        const bIdx = findAscii(buffer, delim, 0)
        if (bIdx < 0) break

        let headerStart = bIdx + delim.length
        if (buffer[headerStart] === 0x0d && buffer[headerStart + 1] === 0x0a) {
          headerStart += 2
        } else if (buffer[headerStart] === 0x0a) {
          headerStart += 1
        }

        const headerEnd = findAscii(buffer, '\r\n\r\n', headerStart)
        if (headerEnd < 0) break

        const headerText = new TextDecoder().decode(buffer.slice(headerStart, headerEnd))
        const lenMatch = /content-length:\s*(\d+)/i.exec(headerText)
        if (!lenMatch) break

        const contentLength = parseInt(lenMatch[1], 10)
        const dataStart = headerEnd + 4
        const dataEnd = dataStart + contentLength
        if (buffer.length < dataEnd) break  // 帧还没收齐，等下一块

        setFrame(buffer.slice(dataStart, dataEnd))
        buffer = buffer.slice(dataEnd)
        progressed = true
      }

      // 防止解析异常导致缓冲区无限增长
      if (buffer.length > MAX_BUFFERED_BYTES) {
        buffer = new Uint8Array(0)
      }

      const { done, value } = await reader.read()
      if (done) break
      if (value) buffer = concatUint8(buffer, value)
    }
  } catch (e) {
    if (ac.signal.aborted || destroyed) return
    // 其它错误走下面重连
  }

  if (!destroyed) {
    reconnectTimeout = setTimeout(() => runStream(false), RECONNECT_DELAY_MS)
  }
}

/* ---------- 设置 / 抓帧 ---------- */

const captureFrame = () => {
  const url = `/api/capture_image?source=${camera.value.index}`;

  const link = document.createElement('a');
  link.href = url;
  link.download = `camera_${camera.value.index}_image.jpg`;
  document.body.appendChild(link);
  link.click();
  document.body.removeChild(link);
}

const captureRawFrame = () => {
  const url = `/api/capture_binary?source=${camera.value.index}`;

  const link = document.createElement('a');
  link.href = url;
  link.download = `camera_${camera.value.index}_raw.bin`;
  document.body.appendChild(link);
  link.click();
  document.body.removeChild(link);
}

const saveSettings = async () => {
  showLoading()
  settingsSaving.value = true;
  await fetch('/api/set_camera_config', {
    method: 'POST',
    body: JSON.stringify({
      index: camera.value.index,
      image_format: selectedImageFormatId.value,
      jpeg_quality: selectedQuality.value
    })
  }).then(res => {
    if (res.ok) {
      saveStatusSnackbar.value = true;
      saveStatusSnackbarText.value = "Settings saved";
    } else {
      saveStatusSnackbar.value = true;
      saveStatusSnackbarText.value = "Failed to save settings";
    }
  }).finally(() => {
    settingsSaving.value = false;
    settingsDialog.value = false;
    runStream(true)
  })
}

watch(selectedImageFormatId, () => {
  if (selectedFormat.value?.quality) {
    selectedQuality.value = selectedFormat.value?.quality.default ?? selectedFormat.value?.quality.max ?? 90;
  }
})

onMounted(() => {
  runStream(true)
})

onUnmounted(() => {
  destroyed = true
  stopStream()
  if (reconnectTimeout) {
    clearTimeout(reconnectTimeout)
    reconnectTimeout = null
  }
  if (currentObjectUrl) {
    URL.revokeObjectURL(currentObjectUrl)
    currentObjectUrl = null
  }
})
</script>
