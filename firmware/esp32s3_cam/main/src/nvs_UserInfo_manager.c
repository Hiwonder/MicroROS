#include "esp_log.h"
#include "nvs_flash.h"
#include "cJSON.h"
#include "nvs_UserInfo_manager.h"

#define TAG   "nvs_UserInfo_manager"

/*
  nvs内部存储规划：
      “ros_domain_id”: xx(uint32_t)
      "agent_ip": xx(string-xx.xx.xx.xx)
      “agent_port”: xx(uint32_t)
      “max_tx_power”: xx(uint32_t)
      “saved_list”：{ [0] = {"ssid": xx(string) ,
                             "password": xx(string)
                            }
                      ...
                    }
*/

/*字符串 读取*/
static esp_err_t nvs_load_str(char * key_name, char **str){
    nvs_handle_t h;
    esp_err_t e = nvs_open(NVS_NameSpace, NVS_READWRITE, &h);    /*打开NVS空间*/
    if (e != ESP_OK){
        ESP_LOGE(TAG, "Error (%s) opening NVS handle!", esp_err_to_name(e));
        return e;            
    }

    size_t len = 0;
    e = nvs_get_str(h, key_name, NULL, &len);
    if(e != ESP_OK){ // 先拿长度
        /*键值对不存在，默认现场创建该键值对(值默认为空)*/
        if(e == ESP_ERR_NVS_NOT_FOUND){
            e = nvs_set_str(h, key_name, "");
            if (e == ESP_OK){
                e = nvs_commit(h);
                nvs_get_str(h, key_name, NULL, &len); //重读一次键值对长度
            }else{
                ESP_LOGE(TAG, "Error (%s) save str key-value!", esp_err_to_name(e));
                return e;
            }

        }else{
            ESP_LOGE(TAG, "Error (%s) find str key-value!", esp_err_to_name(e));
            return e;            
        }        
    }

    char *buf = malloc(len);
    if (buf) e = nvs_get_str(h, key_name, buf, &len);   //再取数据

    
    nvs_close(h);   /*关闭NVS空间并退出*/
    
    ESP_LOGI(TAG, "NVS handle closed.");
    

    *str = (e == ESP_OK) ? buf : NULL;               //数据有效性校验
    if (e != ESP_OK) free(buf);

    return e;
}

/*字符串 写入*/
static esp_err_t nvs_save_str(char * key_name, char *str){
    nvs_handle_t h;
    esp_err_t e = nvs_open(NVS_NameSpace, NVS_READWRITE, &h);   /*打开NVS空间*/
    if (e != ESP_OK){
        ESP_LOGE(TAG, "Error (%s) opening NVS handle!", esp_err_to_name(e));
        return e;
    }

    e = nvs_set_str(h, key_name, str);
    if (e == ESP_OK) e = nvs_commit(h);

    nvs_close(h);   /*关闭NVS空间并退出*/
    ESP_LOGI(TAG, "NVS handle closed.");

    return e;
}

/*int数据 读取*/
static esp_err_t nvs_load_uintvalue(char * key_name, uint32_t *value){
    nvs_handle_t h;
    esp_err_t e = nvs_open(NVS_NameSpace, NVS_READWRITE, &h);    /*打开NVS空间*/
    if (e != ESP_OK){
        ESP_LOGE(TAG, "Error (%s) opening NVS handle!", esp_err_to_name(e));
        return e;            
    }

    e = nvs_get_u32(h, key_name, value);
    if(e != ESP_OK){
        /*键值对不存在，默认现场创建该键值对(值默认为-1)*/
        if(e == ESP_ERR_NVS_NOT_FOUND){
            e = nvs_set_u32(h, key_name, (uint32_t)-1);
            if (e == ESP_OK){
                e = nvs_commit(h);
                *value = (uint32_t)-1;
            }else{
                ESP_LOGE(TAG, "Error (%s) create int key-value!", esp_err_to_name(e));
                return e;
            } 

        }else{
            ESP_LOGE(TAG, "Error (%s) find int key-value!", esp_err_to_name(e));
            return e;            
        }        
    }

    nvs_close(h);   /*关闭NVS空间并退出*/
    ESP_LOGI(TAG, "NVS handle closed.");

    return e;    
}

/*int数据 写入*/
static esp_err_t nvs_save_uintvalue(char * key_name, uint32_t value){
    nvs_handle_t h;
    esp_err_t e = nvs_open(NVS_NameSpace, NVS_READWRITE, &h);   /*打开NVS空间*/
    if (e != ESP_OK){
        ESP_LOGE(TAG, "Error (%s) opening NVS handle!", esp_err_to_name(e));
        return e;
    }

    e = nvs_set_u32(h, key_name, value);
    if (e == ESP_OK) e = nvs_commit(h);

    nvs_close(h);   /*关闭NVS空间并退出*/
    ESP_LOGI(TAG, "NVS handle closed.");

    return e;
}


/*ROS节点ID 读取*/
esp_err_t nvs_load_DomainID(uint32_t *id){
    return nvs_load_uintvalue(NVS_ROSDomainID_KEY, id);
}

/*ROS节点ID 写入*/
esp_err_t nvs_save_DomainID(uint32_t id){
    return nvs_save_uintvalue(NVS_ROSDomainID_KEY, id);
}

/*ROS agent IP 读取*/
esp_err_t nvs_load_agentIP(char **ip){
    return nvs_load_str(NVS_AgentIP_KEY, ip);
}

/*ROS agent IP 写入*/
esp_err_t nvs_save_agentIP(char *ip){
    return nvs_save_str(NVS_AgentIP_KEY, ip);
}

/*ROS agent UDP端口 读取*/
esp_err_t nvs_load_agentPort(uint32_t *port){
    return nvs_load_uintvalue(NVS_AgentPort_KEY, port);
}

/*ROS agent UDP端口 写入*/
esp_err_t nvs_save_agentPort(uint32_t port){
    return nvs_save_uintvalue(NVS_AgentPort_KEY, port);
}

/*ROS 话题命名空间 读取*/
esp_err_t nvs_load_rosNamespace(char **ns){
    return nvs_load_str(NVS_ROS_NAMESPACE_KEY, ns);
}

/*ROS 话题命名空间 写入*/
esp_err_t nvs_save_rosNamespace(char *ns){
    return nvs_save_str(NVS_ROS_NAMESPACE_KEY, ns);
}

/*WIFI 发射功率 读取*/
esp_err_t nvs_load_TXpower(uint32_t *power){
    return nvs_load_uintvalue(NVS_MaxTXPower_KEY, power);
}

/*WIFI 发射功率 写入*/
esp_err_t nvs_save_TXpower(uint32_t power){
    return nvs_save_uintvalue(NVS_MaxTXPower_KEY, power);
}


/*完整AP配置列表 读取*/
esp_err_t nvs_load_APconfig(char **APconfigs){
    return nvs_load_str(NVS_APconfig_LIST_KEY, APconfigs);
}

/*完整AP配置列表 写入*/
esp_err_t nvs_save_APconfig(char *APconfigs){
    return nvs_save_str(NVS_APconfig_LIST_KEY, APconfigs);
}

/*删除第 N 项AP配置（其余自动前移）*/
esp_err_t nvs_saved_delete_APconfig(int index){
    char *raw = NULL;
    if (nvs_load_APconfig(&raw) != ESP_OK) return ESP_FAIL; /*完整配置列表 读取*/

    /*将完整配置解析到arr（内部新动态分配空间），原始nvs数据raw释放*/
    cJSON *arr = cJSON_Parse(raw);
    free(raw);

    /*该数据为空或不是JSON数组的形式*/
    if (!arr || !cJSON_IsArray(arr)) { cJSON_Delete(arr); return ESP_FAIL; }

    /*校验操作项序号是否有效*/
    int APnum = cJSON_GetArraySize(arr);    //已有AP配置项数
    if(APnum < (index + 1)){
        ESP_LOGE(TAG, "Not enough items to operate");
        cJSON_Delete(arr);
        return ESP_FAIL;
    }

    // cJSON 的数组删除自带“后面元素前移”
    cJSON_DeleteItemFromArray(arr, index);

    /*将字符串重新构造为JSON格式out（内部新动态分配空间），原有字符串arr释放*/
    char *out = cJSON_PrintUnformatted(arr);
    cJSON_Delete(arr);

    esp_err_t e = nvs_save_APconfig(out);   /*完整配置列表 写入*/
    free(out);
    return e;
}

/*把第 N 项AP配置置顶（其余自动后移）*/
esp_err_t nvs_saved_set_default_APconfig(int index){
    char *raw = NULL;
    if (nvs_load_APconfig(&raw) != ESP_OK) return ESP_FAIL; /*完整配置列表 读取*/

    /*将完整配置解析到arr（内部新动态分配空间），原始nvs数据raw释放*/
    cJSON *arr = cJSON_Parse(raw);
    free(raw);

    /*该数据为空或不是JSON数组的形式*/
    if (!arr || !cJSON_IsArray(arr)) { cJSON_Delete(arr); return ESP_FAIL; }

    /*校验操作项序号是否有效*/
    int APnum = cJSON_GetArraySize(arr);    //已有AP配置项数
    if(APnum < (index + 1)){
        ESP_LOGE(TAG, "Not enough items to operate");
        cJSON_Delete(arr);
        return ESP_FAIL;
    }

    cJSON *item = cJSON_DetachItemFromArray(arr, index);   // 摘下来（其余前移）
    if (!item) { cJSON_Delete(arr); return ESP_ERR_NOT_FOUND; }
    cJSON_InsertItemInArray(arr, 0, item);                  // 插到最前（其余后移）

    /*将字符串重新构造为JSON格式out（内部新动态分配空间），原有字符串arr释放*/
    char *out = cJSON_PrintUnformatted(arr);
    cJSON_Delete(arr);

    esp_err_t e = nvs_save_APconfig(out);   /*完整配置列表 写入*/
    free(out);
    return e;
}

/*置顶AP配置 读取*/
esp_err_t NVS_get_default_APconfig(char ** ssid, char ** password){
    char *raw = NULL;
    esp_err_t load_err = nvs_load_APconfig(&raw);
    
    if (load_err != ESP_OK) return ESP_FAIL; /*完整配置列表 读取*/

    /*将完整配置解析到arr（内部新动态分配空间），原始nvs数据raw释放*/
    cJSON *arr = cJSON_Parse(raw);
    free(raw);
    

    /*该数据为空或不是JSON数组的形式*/
    if (!arr || !cJSON_IsArray(arr)) { cJSON_Delete(arr); return ESP_FAIL; }

    cJSON *item = cJSON_GetArrayItem(arr, 0);   // 读取JSON数组首项
    if (!item) { cJSON_Delete(arr); return ESP_ERR_NOT_FOUND; }

    /*取字段前必须判空：NVS 里的旧数据可能缺键，直接解引用会 LoadProhibited*/
    cJSON *ssid_item = cJSON_GetObjectItemCaseSensitive(item, NVS_APconfig_SSID_KEY);
    cJSON *pass_item = cJSON_GetObjectItemCaseSensitive(item, NVS_APconfig_PASSWORD_KEY);
    if (!cJSON_IsString(ssid_item) || !cJSON_IsString(pass_item)) {
        ESP_LOGW(TAG, "stored AP item has no valid ssid/password, ignore it");
        cJSON_Delete(arr);
        return ESP_ERR_INVALID_ARG;
    }

    
    *ssid = strdup(ssid_item->valuestring);
    *password = strdup(pass_item->valuestring);
    
    if (!*ssid || !*password) {
        free(*ssid); 
        free(*password); 
        *ssid = *password = NULL; 
        return ESP_ERR_NO_MEM; 
    }

    cJSON_Delete(arr);
    return ESP_OK;
}

/*完整AP配置列表 追加写入（新增项自动置顶）*/
esp_err_t NVS_set_default_APconfig(char * ssid, char * password){
    char *raw = NULL;
    if (nvs_load_APconfig(&raw) != ESP_OK) return ESP_FAIL; /*完整配置列表 读取*/

    /*将完整配置解析到arr（内部新动态分配空间），原始nvs数据raw释放*/
    cJSON *arr = cJSON_Parse(raw);
    free(raw);

    /*该数据为空或不是JSON数组的形式*/
    if (!arr || !cJSON_IsArray(arr)) { cJSON_Delete(arr); return ESP_FAIL; }

    /*先按ssid去重，查找之前是否有保存同名项*/
    int array_member_num = cJSON_GetArraySize(arr);  /*当前AP配置列表成员数*/
    cJSON *item;                        /*当前JSON项*/
    char * ssid_exit = NULL;            /*当前获取的 已注册ssid*/
    bool DuplicateName_flag = false;    /*新增ssid 与 已注册ssid 重名标识符*/
    int  dup_index = -1;                /*重名项在数组中的序号*/
    for(int i = 0; i < array_member_num; i++){
        item = cJSON_GetArrayItem(arr, i);   // 读取JSON数组首项
        if (!item) { cJSON_Delete(arr); return ESP_ERR_NOT_FOUND; }

        ssid_exit = cJSON_GetObjectItemCaseSensitive(item, NVS_APconfig_SSID_KEY)->valuestring;
        /*新增ssid 与 已注册ssid 重名*/
        if(strcmp(ssid, ssid_exit) == 0){
            /*重名，覆盖原有配置password*/
            cJSON_SetValuestring(cJSON_GetObjectItemCaseSensitive(item, NVS_APconfig_PASSWORD_KEY), password);

            DuplicateName_flag = true;
            dup_index = i;              /*记录重名项序号，稍后置顶*/
            ESP_LOGI(TAG, "Detect Same ssid, replace...");
            break;
        }
    }

    /*重名：密码已覆盖，额外把该项置顶（其余后移）*/
    if(DuplicateName_flag){
        cJSON *dup_item = cJSON_DetachItemFromArray(arr, dup_index);   // 摘下来（其余前移）
        if (dup_item) {
            cJSON_InsertItemInArray(arr, 0, dup_item);                  // 插到最前（其余后移）
            ESP_LOGI(TAG, "Detect Same ssid, move to top...");
        }
    }

    /*无重名，直接新增*/
    if(!DuplicateName_flag){
        /*构造新增项的JSON字符串*/
        cJSON *item = cJSON_CreateObject();
        /*添加键值对*/
        cJSON_AddStringToObject(item, NVS_APconfig_SSID_KEY, ssid);  
        cJSON_AddStringToObject(item, NVS_APconfig_PASSWORD_KEY, password);
        cJSON_InsertItemInArray(arr, 0, item);                  // 插到最前（其余后移）
        ESP_LOGI(TAG, "Not detect Same ssid, Add...");        

    }

    /*将字符串重新构造为JSON格式out（内部新动态分配空间），原有字符串arr释放*/
    char *out = cJSON_PrintUnformatted(arr);
    cJSON_Delete(arr);

    esp_err_t e = nvs_save_APconfig(out);   /*完整配置列表 写入*/
    free(out);
    return e;

}


/*nvs_UserInfo_manager初始化函数*/
void nvs_UserInfo_manager_init(){
    extern volatile bool ros_domain_id_set;     /*ros_domain_id已修改标志位*/

    /*检测NVS是否已有存储cjson数组格式的 AP配置，
      如没有则先向内写入一个cjson数组框架"[]"方便后续追加写入AP配置键值对*/
    char *APconfigs_r = NULL;
    if(nvs_load_APconfig(&APconfigs_r) == ESP_OK){    //读取正常
        if(strcmp(APconfigs_r, "") == 0){             //键值对的值为空字符串，之前未存储AP配置
            cJSON * tmp = cJSON_CreateArray();
            char *APconfigs_w = cJSON_Print(tmp);
            nvs_save_APconfig(APconfigs_w);
            cJSON_Delete(tmp);
        }
        free(APconfigs_r);       
    }else{
        ESP_LOGE(TAG, "APconfigs first read fail");
    }  
    
    /*检测NVS是否已有存储 ros ID*/
    uint32_t ros_domain_id_r = 0;
    if(nvs_load_DomainID(&ros_domain_id_r) == ESP_OK){    //读取正常
        if(ros_domain_id_r != (uint32_t)-1){             //键值对的值为-1，之前未存储AP配置
           ros_domain_id_set = true;
        }     
    }else{
        ESP_LOGE(TAG, "ros_domain_id first read fail");
    }
}