#include "ssid_manager.h"

#include <algorithm>
#include <esp_log.h>
#include <nvs_flash.h>

#define TAG "SsidManager"
#define NVS_NAMESPACE "wifi"
#define MAX_WIFI_SSID_COUNT 10

SsidManager::SsidManager() {
    LoadFromNvs();
}

SsidManager::~SsidManager() {
}

void SsidManager::Clear() {
    ssid_list_.clear();
    SaveToNvs();
}

void SsidManager::LoadFromNvs() {
    ssid_list_.clear();

    // 从 NVS 的 "wifi" 命名空间加载 SSID 和密码。 / Load SSIDs and passwords from the NVS "wifi" namespace.
    // SSID 键：ssid、ssid1、ssid2，直到 ssid9。 / SSID keys: ssid, ssid1, ssid2, through ssid9.
    // 密码键：password、password1、password2，直到 password9。 / Password keys: password, password1, password2, through password9.
    nvs_handle_t nvs_handle;
    auto ret = nvs_open(NVS_NAMESPACE, NVS_READONLY, &nvs_handle);
    if (ret != ESP_OK) {
        // 命名空间不存在时直接返回。 / Return when the namespace does not exist.
        ESP_LOGW(TAG, "NVS namespace %s doesn't exist", NVS_NAMESPACE);
        return;
    }
    for (int i = 0; i < MAX_WIFI_SSID_COUNT; i++) {
        std::string ssid_key = "ssid";
        if (i > 0) {
            ssid_key += std::to_string(i);
        }
        std::string password_key = "password";
        if (i > 0) {
            password_key += std::to_string(i);
        }
        
        char ssid[33];
        char password[65];
        size_t length = sizeof(ssid);
        if (nvs_get_str(nvs_handle, ssid_key.c_str(), ssid, &length) != ESP_OK) {
            // 键按下标连续写入，遇到第一个缺口即可停止扫描，避免跳过条目造成下标错位。 / Keys are stored sequentially by index, so the first gap ends the scan; skipping an entry would shift the indexes.
            break;
        }
        length = sizeof(password);
        if (nvs_get_str(nvs_handle, password_key.c_str(), password, &length) != ESP_OK) {
            // 密码键缺失按开放网络处理，保留该 SSID 而不是丢弃它。 / A missing password key means an open network, so keep the SSID instead of dropping it.
            ESP_LOGW(TAG, "Password for SSID %s is missing, treat it as an open network", ssid);
            password[0] = '\0';
        }
        ssid_list_.push_back({ssid, password});
    }
    nvs_close(nvs_handle);
}

void SsidManager::SaveToNvs() {
    nvs_handle_t nvs_handle;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &nvs_handle);
    if (err != ESP_OK) {
        // 不再使用 ESP_ERROR_CHECK：NVS 打开失败时只记录日志并放弃本次保存，避免整机 abort。 / No ESP_ERROR_CHECK: on failure just log and skip this save instead of aborting the device.
        ESP_LOGE(TAG, "Failed to open NVS namespace %s: %d", NVS_NAMESPACE, err);
        return;
    }
    for (int i = 0; i < MAX_WIFI_SSID_COUNT; i++) {
        std::string ssid_key = "ssid";
        if (i > 0) {
            ssid_key += std::to_string(i);
        }
        std::string password_key = "password";
        if (i > 0) {
            password_key += std::to_string(i);
        }
        
        if ((size_t)i < ssid_list_.size()) {
            nvs_set_str(nvs_handle, ssid_key.c_str(), ssid_list_[i].ssid.c_str());
            nvs_set_str(nvs_handle, password_key.c_str(), ssid_list_[i].password.c_str());
        } else {
            nvs_erase_key(nvs_handle, ssid_key.c_str());
            nvs_erase_key(nvs_handle, password_key.c_str());
        }
    }
    nvs_commit(nvs_handle);
    nvs_close(nvs_handle);
}

void SsidManager::AddSsid(const std::string& ssid, const std::string& password) {
    // 拦截非法长度，防止越界数据进入 NVS。 / Reject invalid lengths so out-of-range data never reaches NVS.
    if (ssid.empty() || ssid.size() > 32) {
        ESP_LOGW(TAG, "Ignoring invalid SSID, length=%d", (int)ssid.size());
        return;
    }
    if (password.size() > 64) {
        ESP_LOGW(TAG, "Ignoring over-long password, length=%d", (int)password.size());
        return;
    }

    for (auto& item : ssid_list_) {
        ESP_LOGI(TAG, "compare [%s:%d] [%s:%d]", item.ssid.c_str(), (int)item.ssid.size(), ssid.c_str(), (int)ssid.size());
        if (item.ssid == ssid) {
            ESP_LOGW(TAG, "SSID %s already exists, overwrite it", ssid.c_str());
            item.password = password;
            SaveToNvs();
            return;
        }
    }

    if (ssid_list_.size() >= MAX_WIFI_SSID_COUNT) {
        ESP_LOGW(TAG, "SSID list is full, pop one");
        ssid_list_.pop_back();
    }
    // 将新 SSID 插入列表首位。 / Add the new SSID to the front of the list.
    ssid_list_.insert(ssid_list_.begin(), {ssid, password});
    SaveToNvs();
}

void SsidManager::RemoveSsid(int index) {
    if (index < 0 || (size_t)index >= ssid_list_.size()) {
        ESP_LOGW(TAG, "Invalid index %d", index);
        return;
    }
    ssid_list_.erase(ssid_list_.begin() + index);
    SaveToNvs();
}

void SsidManager::SetDefaultSsid(int index) {
    if (index < 0 || (size_t)index >= ssid_list_.size()) {
        ESP_LOGW(TAG, "Invalid index %d", index);
        return;
    }
    // 将指定 SSID 移到列表首位。 / Move the selected SSID to the front of the list.
    auto item = ssid_list_[index];
    ssid_list_.erase(ssid_list_.begin() + index);
    ssid_list_.insert(ssid_list_.begin(), item);
    SaveToNvs();
}
