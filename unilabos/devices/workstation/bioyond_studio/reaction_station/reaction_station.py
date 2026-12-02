import json
import threading
import time
import requests
from typing import List, Dict, Any, Literal
import json
import requests
from pathlib import Path
from datetime import datetime
from decimal import Decimal, InvalidOperation
from unilabos.devices.workstation.bioyond_studio.station import BioyondWorkstation
from unilabos.devices.workstation.bioyond_studio.report_parser import actuals_from_simplified_report
from unilabos.devices.workstation.bioyond_studio.reaction_station.paa_calculator import (
    anhydride_supplement_formula,
    compute_paa_feed,
    nmp_supplement_formula,
)
from unilabos.registry.decorators import not_action
from unilabos.devices.workstation.bioyond_studio.bioyond_rpc import MachineState, name_mismatch_hint
from unilabos.ros.msgs.message_converter import convert_to_ros_msg, Float64, String


def _observation_temperature_change(observe: int, temperature2: float | None, time2: float | None) -> list[dict]:
    """组装启用观察时填写的变温参数。"""
    if observe != 2:
        return []

    def parse(key: str, value: float | None, default: int, minimum: int, maximum: int) -> Decimal:
        if value is None or (isinstance(value, str) and not value.strip()):
            value = default
        try:
            number = Decimal(str(value))
        except InvalidOperation as exc:
            raise ValueError(f"{key} 必须是数值") from exc
        if not number.is_finite() or not minimum <= number <= maximum or number != number.quantize(Decimal("0.01")):
            raise ValueError(f"{key} 必须在 {minimum} 到 {maximum} 之间，最多两位小数")
        return number

    delay = parse("time2", time2, -1, -1, 9999)
    params = [{"m": 1, "n": 0, "Key": "time2", "Value": f"{delay:.2f}"}]
    if delay > 0:
        target = parse("temperature2", temperature2, 0, -999, 999)
        params.append({"m": 1, "n": 0, "Key": "temperature2", "Value": f"{target:.2f}"})
    return params


class BioyondReactor:
    def __init__(self, config: dict = None, deck=None, protocol_type=None, **kwargs):
        self.in_temperature = 0.0
        self.out_temperature = 0.0
        self.pt100_temperature = 0.0
        self.sensor_average_temperature = 0.0
        self.target_temperature = 0.0
        self.setting_temperature = 0.0
        self.viscosity = 0.0
        self.average_viscosity = 0.0
        self.speed = 0.0
        self.force = 0.0

    def update_metrics(self, payload: Dict[str, Any]):
        def _f(v):
            try:
                return float(v)
            except Exception:
                return 0.0
        self.target_temperature = _f(payload.get("targetTemperature"))
        self.setting_temperature = _f(payload.get("settingTemperature"))
        self.in_temperature = _f(payload.get("inTemperature"))
        self.out_temperature = _f(payload.get("outTemperature"))
        self.pt100_temperature = _f(payload.get("pt100Temperature"))
        self.sensor_average_temperature = _f(payload.get("sensorAverageTemperature"))
        self.speed = _f(payload.get("speed"))
        self.force = _f(payload.get("force"))
        self.viscosity = _f(payload.get("viscosity"))
        self.average_viscosity = _f(payload.get("averageViscosity"))


class BioyondReactionStation(BioyondWorkstation):
    """Bioyond反应站类

    继承自BioyondWorkstation,提供反应站特定的业务方法
    """

    bioyond_is_source_of_truth = True

    def __init__(self, config: dict = None, deck=None, protocol_type=None, **kwargs):
        """初始化反应站

        Args:
            config: 配置字典,应包含workflow_mappings等配置
            deck: Deck对象
            protocol_type: 协议类型(由ROS系统传递,此处忽略)
            **kwargs: 其他可能的参数
        """
        if config is None:
            config = {}

        # 将 kwargs 合并到 config 中 (处理扁平化配置如 api_key)
        config.update(kwargs)

        if deck is None and config:
            deck = config.get('deck')

        # 🔧 修复: 确保 Deck 上的 warehouses 具有正确的 UUID (必须在 super().__init__ 之前执行，因为父类会触发同步)
        # 从配置中读取 warehouse_mapping，并应用到实际的 deck 资源上
        if config and "warehouse_mapping" in config and deck:
            warehouse_mapping = config["warehouse_mapping"]
            print(f"正在根据配置更新 Deck warehouse UUIDs... (共有 {len(warehouse_mapping)} 个配置)")

            user_deck = deck
            # 初始化 warehouses 字典
            if not hasattr(user_deck, "warehouses") or user_deck.warehouses is None:
                user_deck.warehouses = {}

            # 1. 尝试从 children 中查找匹配的资源
            for child in user_deck.children:
                # 简单判断: 如果名字在 mapping 中，就认为是 warehouse
                if child.name in warehouse_mapping:
                    user_deck.warehouses[child.name] = child
                    print(f"  - 从子资源中找到 warehouse: {child.name}")

            # 2. 如果还是没找到，且 Deck 类有 setup 方法，尝试调用 setup (针对 Deck 对象正确但未初始化的情况)
            if not user_deck.warehouses and hasattr(user_deck, "setup"):
                print("  - 尝试调用 deck.setup() 初始化仓库...")
                try:
                    user_deck.setup()
                    # setup 后重新检查
                    if hasattr(user_deck, "warehouses") and user_deck.warehouses:
                            print(f"  - setup() 成功，找到 {len(user_deck.warehouses)} 个仓库")
                except Exception as e:
                    print(f"  - 调用 setup() 失败: {e}")

            # 3. 如果仍然为空，可能需要手动创建 (仅针对特定已知的 Deck 类型进行补救，这里暂时只打印警告)
            if not user_deck.warehouses:
                    print("  - ⚠️ 仍然无法找到任何 warehouse 资源！")

            for wh_name, wh_config in warehouse_mapping.items():
                target_uuid = wh_config.get("uuid")

                # 尝试在 deck.warehouses 中查找
                wh_resource = None
                if hasattr(user_deck, "warehouses") and wh_name in user_deck.warehouses:
                    wh_resource = user_deck.warehouses[wh_name]

                # 如果没找到，尝试在所有子资源中查找
                if not wh_resource:
                    wh_resource = user_deck.get_resource(wh_name)

                if wh_resource:
                    if target_uuid:
                        current_uuid = getattr(wh_resource, "uuid", None)
                        print(f"✅ 更新仓库 '{wh_name}' UUID: {current_uuid} -> {target_uuid}")
                        wh_resource.uuid = target_uuid
                    else:
                            print(f"⚠️ 仓库 '{wh_name}' 在配置中没有 UUID")
                else:
                    print(f"❌ 在 Deck 中未找到配置的仓库: '{wh_name}'")

        print(f"BioyondReactionStation初始化 - config包含workflow_mappings: {'workflow_mappings' in (config or {})}")
        if config and 'workflow_mappings' in config:
            print(f"workflow_mappings内容: {config['workflow_mappings']}")

        super().__init__(bioyond_config=config, deck=deck)

        print(f"BioyondReactionStation初始化完成 - workflow_mappings: {self.workflow_mappings}")
        print(f"workflow_mappings长度: {len(self.workflow_mappings)}")

        self.in_temperature = 0.0
        self.out_temperature = 0.0
        self.pt100_temperature = 0.0
        self.sensor_average_temperature = 0.0
        self.target_temperature = 0.0
        self.setting_temperature = 0.0
        self.viscosity = 0.0
        self.average_viscosity = 0.0
        self.speed = 0.0
        self.force = 0.0

        self._frame_to_reactor_id = {1: "reactor_1", 2: "reactor_2", 3: "reactor_3", 4: "reactor_4", 5: "reactor_5"}

        # 用于缓存从 Bioyond 查询的工作流序列
        self._cached_workflow_sequence = []
        # 用于缓存待处理的时间约束
        self.pending_time_constraints = []

        # 从配置中获取 action_names
        self.action_names = self.bioyond_config.get("action_names", {})

        # 动态获取工作流步骤ID
        self.workflow_step_ids = self._fetch_workflow_step_ids()

    def post_init(self, ros_node):
        super().post_init(ros_node)
        # merge 出来的历史工作流堆积会拖慢 Bioyond 排程初始化，启动时后台清理，不阻塞启动
        if self.bioyond_config.get("cleanup_merged_workflows_on_startup", True):
            threading.Thread(target=self._cleanup_merged_workflows_on_startup, daemon=True,
                             name="BioyondWorkflowCleanup").start()

    def _cleanup_merged_workflows_on_startup(self) -> None:
        result = self.clean_all_server_workflows()
        log = self.hardware_interface._logger.info if result.get("code") == 1 else self.hardware_interface._logger.warning
        log(f"[启动清理] {result.get('message')}")

    def _fetch_workflow_step_ids(self) -> Dict[str, Dict[str, str]]:
        """动态获取工作流步骤ID"""
        print("正在从LIMS获取最新工作流步骤ID...")

        api_host = self.bioyond_config.get("api_host")
        api_key = self.bioyond_config.get("api_key")

        if not api_host or not api_key:
            print("API配置缺失，无法动态获取工作流步骤ID")
            return {}

        def call_api(endpoint, data=None):
            url = f"{api_host}{endpoint}"
            payload = {
                "apiKey": api_key,
                "requestTime": datetime.now().isoformat(),
                "data": data if data else {}
            }
            try:
                response = requests.post(url, json=payload, headers={"Content-Type": "application/json"}, timeout=5)
                return response.json()
            except Exception as e:
                print(f"调用API {endpoint} 失败: {e}")
                return None

        # 1. 获取工作流列表
        resp = call_api("/api/lims/workflow/work-flow-list", {"type": 2, "includeDetail": True})
        if not resp:
            print("无法获取工作流列表")
            return {}

        workflows = resp.get("data", [])
        if isinstance(workflows, dict):
            if "list" in workflows:
                workflows = workflows["list"]
            elif "items" in workflows:
                workflows = workflows["items"]

        if not workflows:
            print("工作流列表为空")
            return {}

        new_ids = {}

        #从配置中获取workflow_to_section_map
        workflow_to_section_map = self.bioyond_config.get("workflow_to_section_map", {})

        # 2. 遍历映射表
        for internal_name, section_name in workflow_to_section_map.items():
            # 查找对应的工作流对象
            wf_obj = next((w for w in workflows if w.get("name") == section_name), None)
            if not wf_obj:
                # print(f"未找到工作流: {section_name}")
                continue

            # 获取 subWorkflowId
            sub_wf_id = None
            if wf_obj.get("subWorkflows"):
                sub_wfs = wf_obj.get("subWorkflows")
                if len(sub_wfs) > 0:
                    sub_wf_id = sub_wfs[0].get("id")

            if not sub_wf_id:
                # print(f"工作流 {section_name} 没有子工作流ID")
                continue

            # 3. 获取步骤参数
            step_resp = call_api("/api/lims/workflow/sub-workflow-step-parameters", sub_wf_id)
            if not step_resp or not step_resp.get("data"):
                # print(f"无法获取工作流 {section_name} 的步骤参数")
                continue

            steps_data = step_resp.get("data", {})
            step_name_to_id = {}

            if isinstance(steps_data, dict):
                for s_id, step_list in steps_data.items():
                    if isinstance(step_list, list):
                        for step in step_list:
                            s_name = step.get("name")
                            if s_name:
                                step_name_to_id[s_name] = s_id

            # 4. 匹配 ACTION_NAMES
            target_key = internal_name
            normalized_key = internal_name.lower().replace('(', '_').replace(')', '').replace('-', '_')

            if internal_name in self.action_names:
                target_key = internal_name
            elif normalized_key in self.action_names:
                target_key = normalized_key
            elif internal_name.lower() in self.action_names:
                target_key = internal_name.lower()

            if target_key in self.action_names:
                new_ids[target_key] = {}
                for key, action_display_name in self.action_names[target_key].items():
                    step_id = step_name_to_id.get(action_display_name)
                    if step_id:
                        new_ids[target_key][key] = step_id
                    else:
                        print(f"警告: 工作流 '{section_name}' 中未找到步骤 '{action_display_name}'")

        if not new_ids:
            print("未能获取任何新的步骤ID，使用默认配置")
            return self.bioyond_config.get("workflow_step_ids", {})

        print("成功更新工作流步骤ID")
        return new_ids


    @property
    def workflow_sequence(self) -> str:
        """工作流序列属性 - 返回初始化时查询的工作流列表

        Returns:
            str: 工作流信息的 JSON 字符串
        """
        import json
        return json.dumps(self._cached_workflow_sequence, ensure_ascii=False)

    @workflow_sequence.setter
    @not_action
    def workflow_sequence(self, value: List[str]):
        """设置工作流序列

        Args:
            value: 工作流 ID 列表
        """
        self._cached_workflow_sequence = value

    # ==================== 工作流方法 ====================

    def reactor_taken_out(self):
        """反应器取出"""
        self.append_to_workflow_sequence('{"web_workflow_name": "reactor_taken_out"}')
        reactor_taken_out_params = {"param_values": {}}
        self.pending_task_params.append(reactor_taken_out_params)
        print(f"成功添加反应器取出工作流")
        print(f"当前队列长度: {len(self.pending_task_params)}")
        return json.dumps({"suc": True})

    def scheduler_start(self) -> dict:
        """启动调度器 - 启动Bioyond工作站的任务调度器,开始执行队列中的任务

        Returns:
            dict: 包含return_info的字典,return_info为整型(1=成功)

        Raises:
            BioyondException: 调度器启动失败时抛出异常
        """
        from unilabos.devices.workstation.bioyond_studio.bioyond_rpc import BioyondException

        result = self.hardware_interface.scheduler_start()
        self.hardware_interface._logger.info(f"调度器启动结果: {result}")

        if result != 1:
            error_msg = "启动调度器失败: 有未处理错误,调度无法启动。请检查Bioyond系统状态。"
            self.hardware_interface._logger.error(error_msg)
            raise BioyondException(error_msg)

        return {"return_info": result}

    @not_action
    def _resolve_material_id(self, assign_material_name: str) -> str:
        """物料名称转 Bioyond ID，未命中时报错并提示相近名称（须在追加工作流前调用，避免序列与参数队列错位）"""
        if not assign_material_name:
            raise ValueError("物料名称不能为空")
        material_id = self.hardware_interface._get_material_id_by_name(assign_material_name.strip(), strict=True)
        if material_id is None:
            hint = name_mismatch_hint(assign_material_name.strip(), self.hardware_interface.get_available_materials())
            self._discard_pending_workflow(f"物料名称 {assign_material_name} 校验失败")
            raise ValueError(f"物料名称「{assign_material_name}」在 Bioyond 库存中不存在（区分大小写），本次已累积的步骤已全部清空，请修正后从头重新运行。{hint}")
        return material_id

    def reactor_taken_in(
        self,
        assign_material_name: str,
        cutoff: str = "900000",
        temperature: float = -10.00
    ):
        """反应器放入

        Args:
            assign_material_name[物料名称]: 物料名称(补充液名称，不能为空)
            cutoff[粘度上限]: 粘度上限(需为有效数字字符串,默认 "900000")
            temperature[温度(℃)]: 温度设定(C,范围:-50.00 至 100.00)

        Returns:
            str: JSON 字符串,格式为 {"suc": True}

        Raises:
            ValueError: 若物料名称无效或 cutoff 格式错误
        """
        if not assign_material_name:
            raise ValueError("物料名称不能为空")
        try:
            float(cutoff)
        except ValueError:
            raise ValueError("cutoff 必须是有效的数字字符串")

        material_id = self._resolve_material_id(assign_material_name)
        self.append_to_workflow_sequence('{"web_workflow_name": "reactor_taken_in"}')

        if isinstance(temperature, str):
            temperature = float(temperature)


        step_id = self.workflow_step_ids["reactor_taken_in"]["config"]
        reactor_taken_in_params = {
            "param_values": {
                step_id: {
                    self.action_names["reactor_taken_in"]["config"]: [
                        {"m": 0, "n": 3, "Key": "cutoff", "Value": cutoff},
                        {"m": 0, "n": 3, "Key": "assignMaterialName", "Value": material_id}
                    ],
                    self.action_names["reactor_taken_in"]["stirring"]: [
                        {"m": 0, "n": 3, "Key": "temperature", "Value": f"{temperature:.2f}"}
                    ]
                }
            }
        }

        self.pending_task_params.append(reactor_taken_in_params)
        print(f"成功添加反应器放入参数: material={assign_material_name}->ID:{material_id}, cutoff={cutoff}, temp={temperature:.2f}")
        print(f"当前队列长度: {len(self.pending_task_params)}")
        return json.dumps({"suc": True})

    def solid_feeding_vials(
        self,
        material_id: Literal["Salt", "Flour", "BTDA"],
        assign_material_name: str = None,
        temperature: float = 25.00,
        torque_variation: Literal["NO", "YES"] = "NO",
        time: str = "0",
        temperature2: float | None = 0,
        time2: float | None = -1,
    ):
        """固体进料小瓶

        Args:
            material_id[粉末类型]: 粉末类型，从下拉框选择 Salt / Flour / BTDA
            time[观察时间(分钟)]: 观察时间(分钟)
            torque_variation[是否观察]: 是否观察，NO=否，YES=是
            assign_material_name[物料名称]: 物料名称(用于获取试剂瓶位ID)
            temperature[温度(℃)]: 温度设定(C)
            temperature2[变温温度(℃)]: 启用观察且变温时间大于 0 时的目标温度，默认 0 ℃
            time2[变温时间(分钟)]: 从观察开始到启动变温的分钟数，默认 -1，小于等于 0 时不变温
        """
        # 参数映射
        material_map = {"Salt": "1", "Flour": "2", "BTDA": "3", "1": "1", "2": "2", "3": "3"}
        torque_map = {"NO": "1", "YES": "2", 1: "1", 2: "2", "1": "1", "2": "2"}

        mapped_material_id = material_map.get(str(material_id), str(material_id))
        mapped_torque_variation = int(torque_map.get(str(torque_variation), "1"))
        change_params = _observation_temperature_change(mapped_torque_variation, temperature2, time2)

        self.append_to_workflow_sequence('{"web_workflow_name": "Solid_feeding_vials"}')
        material_id_m = self.hardware_interface._get_material_id_by_name(assign_material_name) if assign_material_name else None

        if isinstance(temperature, str):
            temperature = float(temperature)

        feeding_step_id = self.workflow_step_ids["solid_feeding_vials"]["feeding"]
        observe_step_id = self.workflow_step_ids["solid_feeding_vials"]["observe"]

        solid_feeding_vials_params = {
            "param_values": {
                feeding_step_id: {
                    self.action_names["solid_feeding_vials"]["feeding"]: [
                        {"m": 0, "n": 3, "Key": "materialId", "Value": mapped_material_id},
                        {"m": 0, "n": 3, "Key": "assignMaterialName", "Value": material_id_m} if material_id_m else {}
                    ]
                },
                observe_step_id: {
                    self.action_names["solid_feeding_vials"]["observe"]: [
                        {"m": 1, "n": 0, "Key": "time", "Value": time},
                        {"m": 1, "n": 0, "Key": "torqueVariation", "Value": str(mapped_torque_variation)},
                        {"m": 1, "n": 0, "Key": "temperature", "Value": f"{temperature:.2f}"},
                        *change_params,
                    ]
                }
            }
        }

        self.pending_task_params.append(solid_feeding_vials_params)
        print(f"成功添加固体进料小瓶参数: material_id={material_id}, time={time}min, torque={torque_variation}, temp={temperature:.2f}C")
        print(f"当前队列长度: {len(self.pending_task_params)}")
        return json.dumps({"suc": True})

    def liquid_feeding_vials_non_titration(
        self,
        assign_material_name: str,
        volume_formula: str,
        temperature: float = 25.00,
        titration_type: Literal["NO", "YES"] = "NO",
        torque_variation: Literal["NO", "YES"] = "NO",
        time: str = "0",
        time2: float | None = -1,
        temperature2: float | None = 0,
    ):
        """液体进料-小瓶（非滴定）

        Args:
            volume_formula[分液公式(ml)]: 分液公式（ml），输入常数或公式，如"1+2*{{4-0-5}}"
            assign_material_name[物料名称]: 物料名称
            titration_type[是否滴定]: 是否滴定，NO=否，YES=是
            time[观察时间(分钟)]: 观察时间(分钟)
            torque_variation[是否观察]: 是否观察，NO=否，YES=是
            temperature[温度(℃)]: 温度(C)
            time2[变温时间(分钟)]: 从观察开始到启动变温的分钟数，默认 -1，小于等于 0 时不变温
            temperature2[变温温度(℃)]: 启用观察且变温时间大于 0 时的目标温度，默认 0 ℃
        """
        # 参数映射
        titration_map = {"NO": "1", "YES": "2", "1": "1", "2": "2"}
        torque_map = {"NO": "1", "YES": "2", 1: "1", 2: "2", "1": "1", "2": "2"}

        mapped_titration_type = titration_map.get(str(titration_type), "1")
        mapped_torque_variation = int(torque_map.get(str(torque_variation), "1"))

        change_params = _observation_temperature_change(mapped_torque_variation, temperature2, time2)
        material_id = self._resolve_material_id(assign_material_name)
        self.append_to_workflow_sequence('{"web_workflow_name": "Liquid_feeding_vials(non-titration)"}')

        if isinstance(temperature, str):
            temperature = float(temperature)

        liquid_step_id = self.workflow_step_ids["liquid_feeding_vials_non_titration"]["liquid"]
        observe_step_id = self.workflow_step_ids["liquid_feeding_vials_non_titration"]["observe"]

        params = {
            "param_values": {
                liquid_step_id: {
                    self.action_names["liquid_feeding_vials_non_titration"]["liquid"]: [
                        {"m": 0, "n": 3, "Key": "volumeFormula", "Value": volume_formula},
                        {"m": 0, "n": 3, "Key": "assignMaterialName", "Value": material_id},
                        {"m": 0, "n": 3, "Key": "titrationType", "Value": mapped_titration_type}
                    ]
                },
                observe_step_id: {
                    self.action_names["liquid_feeding_vials_non_titration"]["observe"]: [
                        {"m": 1, "n": 0, "Key": "time", "Value": time},
                        {"m": 1, "n": 0, "Key": "torqueVariation", "Value": str(mapped_torque_variation)},
                        {"m": 1, "n": 0, "Key": "temperature", "Value": f"{temperature:.2f}"},
                        *change_params,
                    ]
                }
            }
        }

        self.pending_task_params.append(params)
        print(f"成功添加液体进料-小瓶（非滴定）参数: volume={volume_formula}μL, material={assign_material_name}->ID:{material_id}")
        print(f"当前队列长度: {len(self.pending_task_params)}")
        return json.dumps({"suc": True})

    def liquid_feeding_solvents(
        self,
        assign_material_name: str,
        solvents = None,
        temperature: float = 25.00,
        titration_type: Literal["NO", "YES"] = "NO",
        torque_variation: Literal["NO", "YES"] = "YES",
        time: str = "360",
        volume: str = None,
        temperature2: float | None = 0,
        time2: float | None = -1,
    ):
        """液体进料-溶剂

        Args:
            assign_material_name[物料名称]: 物料名称
            volume[分液体积（ml）]: 分液体积（ml），单独使用反应站时必填；联动配液站时留空，由溶剂信息自动计算
            solvents[溶剂信息]: 【配液联动】由配液站「计算实验设计」的溶剂信息连线传入，单独使用时不填
            titration_type[是否滴定]: 是否滴定，NO=否，YES=是
            time[观察时间(分钟)]: 观察时间(分钟)
            torque_variation[是否观察]: 是否观察，NO=否，YES=是
            temperature[温度(℃)]: 温度设定(C)
            temperature2[变温温度(℃)]: 启用观察且变温时间大于 0 时的目标温度，默认 0 ℃
            time2[变温时间(分钟)]: 从观察开始到启动变温的分钟数，默认 -1，小于等于 0 时不变温
        """
        # 参数映射
        titration_map = {"NO": "1", "YES": "2", "1": "1", "2": "2"}
        torque_map = {"NO": "1", "YES": "2", 1: "1", 2: "2", "1": "1", "2": "2"}

        mapped_titration_type = titration_map.get(str(titration_type), "1")
        mapped_torque_variation = int(torque_map.get(str(torque_variation), "1"))
        change_params = _observation_temperature_change(mapped_torque_variation, temperature2, time2)

        # 处理 volume 参数:优先使用直接传入的 volume,否则从 solvents 中提取
        if not volume and solvents is not None:
            # 参数类型转换:如果是字符串则解析为字典
            if isinstance(solvents, str):
                try:
                    solvents = json.loads(solvents)
                except json.JSONDecodeError as e:
                    raise ValueError(f"solvents参数JSON解析失败: {str(e)}")

            # 参数验证
            if not isinstance(solvents, dict):
                raise ValueError("solvents 必须是字典类型或有效的JSON字符串")

            # 提取 additional_solvent 值
            additional_solvent = solvents.get("additional_solvent")
            if additional_solvent is None:
                raise ValueError("solvents 中没有找到 additional_solvent 字段")

            # 转换为微升(μL) - 从毫升(mL)转换
            volume = str(float(additional_solvent) * 1000)
        elif volume is None:
            raise ValueError("必须提供 volume 或 solvents 参数之一")

        material_id = self._resolve_material_id(assign_material_name)
        self.append_to_workflow_sequence('{"web_workflow_name": "Liquid_feeding_solvents"}')

        if isinstance(temperature, str):
            temperature = float(temperature)

        liquid_step_id = self.workflow_step_ids["liquid_feeding_solvents"]["liquid"]
        observe_step_id = self.workflow_step_ids["liquid_feeding_solvents"]["observe"]

        params = {
            "param_values": {
                liquid_step_id: {
                    self.action_names["liquid_feeding_solvents"]["liquid"]: [
                        {"m": 0, "n": 1, "Key": "titrationType", "Value": mapped_titration_type},
                        {"m": 0, "n": 1, "Key": "volume", "Value": volume},
                        {"m": 0, "n": 1, "Key": "assignMaterialName", "Value": material_id}
                    ]
                },
                observe_step_id: {
                    self.action_names["liquid_feeding_solvents"]["observe"]: [
                        {"m": 1, "n": 0, "Key": "time", "Value": time},
                        {"m": 1, "n": 0, "Key": "torqueVariation", "Value": str(mapped_torque_variation)},
                        {"m": 1, "n": 0, "Key": "temperature", "Value": f"{temperature:.2f}"},
                        *change_params,
                    ]
                }
            }
        }

        self.pending_task_params.append(params)
        print(f"成功添加液体进料溶剂参数: material={assign_material_name}->ID:{material_id}, volume={volume}μL")
        print(f"当前队列长度: {len(self.pending_task_params)}")
        return json.dumps({"suc": True})

    def liquid_feeding_titration(
        self,
        assign_material_name: str,
        volume_formula: str,
        temperature: float = 25.00,
        titration_type: Literal["NO", "YES"] = "YES",
        torque_variation: Literal["NO", "YES"] = "YES",
        time: str = "90"
    ):
        """液体进料-小瓶（滴定）

        单独使用反应站时的滴定投料，直接填写分液公式。联动配液站自动计算请使用「【配液联动】液体进料-小瓶（滴定）」。

        Args:
            assign_material_name[物料名称]: 物料名称
            volume_formula[分液公式(ml)]: 分液公式（ml），输入常数或公式，如"1+2*{{4-0-5}}"
            titration_type[是否滴定]: 是否滴定，NO=否，YES=是
            time[观察时间(分钟)]: 观察时间(分钟)
            torque_variation[是否观察]: 是否观察，NO=否，YES=是
            temperature[温度(℃)]: 温度(C)
        """
        return self._liquid_feeding_titration_impl(
            assign_material_name=assign_material_name,
            volume_formula=volume_formula,
            titration_type=titration_type,
            time=time,
            torque_variation=torque_variation,
            temperature=temperature,
        )

    def liquid_feeding_titration_linked(
        self,
        assign_material_name: str,
        x_value: str,
        feeding_order_data: str,
        extracted_actuals: str,
        temperature: float = 25.00,
        titration_type: Literal["NO", "YES"] = "YES",
        torque_variation: Literal["NO", "YES"] = "YES",
        time: str = "90"
    ):
        """【配液联动】液体进料-小瓶（滴定）

        联动配液站时的滴定投料，根据配液站的投料顺序和实际加料量自动计算分液公式 1000*(m二酐-x)*V二酐滴定/m二酐滴定。

        Args:
            assign_material_name[物料名称]: 物料名称
            x_value[x值]: 自动计算公式中的x值，格式如 "1-2-3"，需手动填写
            feeding_order_data[投料顺序数据]: 【配液联动】由配液站「计算实验设计」的投料顺序连线传入
            extracted_actuals[实际加料量数据]: 【配液联动】由「提取实际加料量」连线传入
            titration_type[是否滴定]: 是否滴定，NO=否，YES=是
            time[观察时间(分钟)]: 观察时间(分钟)
            torque_variation[是否观察]: 是否观察，NO=否，YES=是
            temperature[温度(℃)]: 温度(C)
        """
        return self._liquid_feeding_titration_impl(
            assign_material_name=assign_material_name,
            x_value=x_value,
            feeding_order_data=feeding_order_data,
            extracted_actuals=extracted_actuals,
            titration_type=titration_type,
            time=time,
            torque_variation=torque_variation,
            temperature=temperature,
        )

    def _liquid_feeding_titration_impl(
        self,
        assign_material_name: str,
        volume_formula: str = None,
        x_value: str = None,
        feeding_order_data: str = None,
        extracted_actuals: str = None,
        titration_type: str = "YES",
        time: str = "90",
        torque_variation: str = "YES",
        temperature: float = 25.00
    ):
        """液体进料-小瓶（滴定）的实际实现，供单独使用和配液联动两个动作共用

        支持两种模式:
        1. 直接提供 volume_formula
        2. 自动计算公式: 提供 x_value, feeding_order_data, extracted_actuals

        自动公式模板: 1000*(m二酐-x)*V二酐滴定/m二酐滴定
        其中:
        - m二酐滴定 = actualTargetWeigh (从extracted_actuals获取)
        - V二酐滴定 = actualVolume (从extracted_actuals获取)
        - x = x_value (手工输入)
        - m二酐 = feeding_order中type为"main_anhydride"的amount值
        """
        # 参数映射
        titration_map = {"NO": "1", "YES": "2", "1": "1", "2": "2"}
        torque_map = {"NO": "1", "YES": "2", 1: "1", 2: "2", "1": "1", "2": "2"}

        mapped_titration_type = titration_map.get(str(titration_type), "2")
        mapped_torque_variation = int(torque_map.get(str(torque_variation), "1"))

        material_id = self._resolve_material_id(assign_material_name)
        self.append_to_workflow_sequence('{"web_workflow_name": "Liquid_feeding(titration)"}')

        if isinstance(temperature, str):
            temperature = float(temperature)

        # 如果没有直接提供volume_formula,则自动计算
        if not volume_formula and x_value and feeding_order_data and extracted_actuals:
            # 1. 解析 feeding_order_data 获取 m二酐
            if isinstance(feeding_order_data, str):
                try:
                    feeding_order_data = json.loads(feeding_order_data)
                except json.JSONDecodeError as e:
                    raise ValueError(f"feeding_order_data JSON解析失败: {str(e)}")

            # 支持两种格式:
            # 格式1: 直接是数组 [{...}, {...}]
            # 格式2: 对象包裹 {"feeding_order": [{...}, {...}]}
            if isinstance(feeding_order_data, list):
                feeding_order_list = feeding_order_data
            elif isinstance(feeding_order_data, dict):
                feeding_order_list = feeding_order_data.get("feeding_order", [])
            else:
                raise ValueError("feeding_order_data 必须是数组或包含feeding_order的字典")

            # 从feeding_order中找到main_anhydride的amount
            m_anhydride = None
            for item in feeding_order_list:
                if item.get("type") == "main_anhydride":
                    m_anhydride = item.get("amount")
                    break

            if m_anhydride is None:
                raise ValueError("在feeding_order中未找到type为'main_anhydride'的条目")

            # 2. 解析 extracted_actuals 获取 actualTargetWeigh 和 actualVolume
            if isinstance(extracted_actuals, str):
                try:
                    extracted_actuals_obj = json.loads(extracted_actuals)
                except json.JSONDecodeError as e:
                    raise ValueError(f"extracted_actuals JSON解析失败: {str(e)}")
            else:
                extracted_actuals_obj = extracted_actuals

            # 获取actuals数组
            actuals_list = extracted_actuals_obj.get("actuals", [])
            if not actuals_list:
                # actuals为空,无法自动生成公式,回退到手动模式
                print(f"警告: extracted_actuals中actuals数组为空,无法自动生成公式,请手动提供volume_formula")
                volume_formula = None  # 清空,触发后续的错误检查
            else:
                # 根据assign_material_name匹配对应的actual数据
                # 假设order_code中包含物料名称
                matched_actual = None
                for actual in actuals_list:
                    order_code = actual.get("order_code", "")
                    # 简单匹配:如果order_code包含物料名称
                    if assign_material_name in order_code:
                        matched_actual = actual
                        break

                # 如果没有匹配到,使用第一个
                if not matched_actual and actuals_list:
                    matched_actual = actuals_list[0]

                if not matched_actual:
                    raise ValueError("无法从extracted_actuals中获取实际加料量数据")

                m_anhydride_titration = matched_actual.get("actualTargetWeigh")  # m二酐滴定
                v_anhydride_titration = matched_actual.get("actualVolume")       # V二酐滴定

                if m_anhydride_titration is None or v_anhydride_titration is None:
                    raise ValueError(f"实际加料量数据不完整: actualTargetWeigh={m_anhydride_titration}, actualVolume={v_anhydride_titration}")

                # 3. 构建公式: 1000*(m二酐-x)*V二酐滴定/m二酐滴定
                # x_value 格式如 "{{1-2-3}}",保留完整格式(包括花括号)直接替换到公式中
                volume_formula = f"1000*({m_anhydride}-{x_value})*{v_anhydride_titration}/{m_anhydride_titration}"

                print(f"自动生成滴定公式: {volume_formula}")
                print(f"  m二酐={m_anhydride}, x={x_value}, V二酐滴定={v_anhydride_titration}, m二酐滴定={m_anhydride_titration}")

        elif not volume_formula:
            raise ValueError("必须提供 volume_formula 或 (x_value + feeding_order_data + extracted_actuals)")

        liquid_step_id = self.workflow_step_ids["liquid_feeding_titration"]["liquid"]
        observe_step_id = self.workflow_step_ids["liquid_feeding_titration"]["observe"]

        params = {
            "param_values": {
                liquid_step_id: {
                    self.action_names["liquid_feeding_titration"]["liquid"]: [
                        {"m": 0, "n": 3, "Key": "volumeFormula", "Value": volume_formula},
                        {"m": 0, "n": 3, "Key": "titrationType", "Value": mapped_titration_type},
                        {"m": 0, "n": 3, "Key": "assignMaterialName", "Value": material_id}
                    ]
                },
                observe_step_id: {
                    self.action_names["liquid_feeding_titration"]["observe"]: [
                        {"m": 1, "n": 0, "Key": "time", "Value": time},
                        {"m": 1, "n": 0, "Key": "torqueVariation", "Value": str(mapped_torque_variation)},
                        {"m": 1, "n": 0, "Key": "temperature", "Value": f"{temperature:.2f}"}
                    ]
                }
            }
        }

        self.pending_task_params.append(params)
        print(f"成功添加液体进料滴定参数: volume={volume_formula}μL, material={assign_material_name}->ID:{material_id}")
        print(f"当前队列长度: {len(self.pending_task_params)}")
        return json.dumps({"suc": True})

    def _extract_actuals_from_report(self, report) -> Dict[str, Any]:
        """从配液站简化报告取实际加料量（与配液站同一套解析：按步骤名区分 10%/90% 称量）"""
        return actuals_from_simplified_report(report)

    def extract_actuals_from_batch_reports(self, batch_reports_result: str) -> dict:
        print(f"[DEBUG] extract_actuals 收到原始数据: {batch_reports_result[:500]}...")  # 打印前500字符
        try:
            obj = json.loads(batch_reports_result) if isinstance(batch_reports_result, str) else batch_reports_result
            if isinstance(obj, dict) and "return_info" in obj:
                inner = obj["return_info"]
                obj = json.loads(inner) if isinstance(inner, str) else inner
            reports = obj.get("reports", []) if isinstance(obj, dict) else []
            print(f"[DEBUG] 解析后的 reports 数组长度: {len(reports)}")
        except Exception as e:
            print(f"[DEBUG] 解析异常: {e}")
            reports = []

        # 配液任务失败 / 超时时称量值不可信，不能拿去算滴定量，直接中止
        unfinished = [
            f"{r.get('order_code')}({r.get('status')}: {r.get('error') or r.get('completion_status')})"
            for r in reports
            if r.get("status", "completed") != "completed"
        ]
        if unfinished:
            raise ValueError(f"以下配液任务未成功完成，无法提取实际加料量: {', '.join(unfinished)}")

        actuals = []
        for i, r in enumerate(reports):
            print(f"[DEBUG] 处理 report[{i}]: order_code={r.get('order_code')}, has_extracted={r.get('extracted') is not None}, has_report={r.get('report') is not None}")
            order_code = r.get("order_code")
            order_id = r.get("order_id")
            ex = r.get("extracted")
            if isinstance(ex, dict) and (ex.get("actualTargetWeigh") is not None or ex.get("actualVolume") is not None):
                print(f"[DEBUG] 从 extracted 字段提取: actualTargetWeigh={ex.get('actualTargetWeigh')}, actualVolume={ex.get('actualVolume')}")
                actuals.append({
                    "order_code": order_code,
                    "order_id": order_id,
                    "actualTargetWeigh": ex.get("actualTargetWeigh"),
                    "actualVolume": ex.get("actualVolume")
                })
                continue
            report = r.get("report")
            vals = self._extract_actuals_from_report(report) if report else {"actualTargetWeigh": None, "actualVolume": None}
            print(f"[DEBUG] 从 report 字段提取: {vals}")
            actuals.append({
                "order_code": order_code,
                "order_id": order_id,
                **vals
            })

        print(f"[DEBUG] 最终提取的 actuals 数组长度: {len(actuals)}")
        result = {
            "return_info": json.dumps({"actuals": actuals}, ensure_ascii=False)
        }
        print(f"[DEBUG] 返回结果: {result}")
        return result

    @not_action
    def process_temperature_cutoff_report(self, report_request) -> Dict[str, Any]:
        try:
            data = report_request.data
            def _f(v):
                try:
                    return float(v)
                except Exception:
                    return 0.0
            self.target_temperature = _f(data.get("targetTemperature"))
            self.setting_temperature = _f(data.get("settingTemperature"))
            self.in_temperature = _f(data.get("inTemperature"))
            self.out_temperature = _f(data.get("outTemperature"))
            self.pt100_temperature = _f(data.get("pt100Temperature"))
            self.sensor_average_temperature = _f(data.get("sensorAverageTemperature"))
            self.speed = _f(data.get("speed"))
            self.force = _f(data.get("force"))
            self.viscosity = _f(data.get("viscosity"))
            self.average_viscosity = _f(data.get("averageViscosity"))

            try:
                if hasattr(self, "_ros_node") and self._ros_node is not None:
                    props = [
                        "in_temperature","out_temperature","pt100_temperature","sensor_average_temperature",
                        "target_temperature","setting_temperature","viscosity","average_viscosity",
                        "speed","force"
                    ]
                    for name in props:
                        pub = self._ros_node._property_publishers.get(name)
                        if pub:
                            pub.publish_property()
                    frame = data.get("frameCode")
                    reactor_id = None
                    try:
                        reactor_id = self._frame_to_reactor_id.get(int(frame))
                    except Exception:
                        reactor_id = None
                    if reactor_id and hasattr(self._ros_node, "sub_devices"):
                        child = self._ros_node.sub_devices.get(reactor_id)
                        if child and hasattr(child, "driver_instance"):
                            child.driver_instance.update_metrics(data)
                            pubs = getattr(child.ros_node_instance, "_property_publishers", {})
                            for name in props:
                                p = pubs.get(name)
                                if p:
                                    p.publish_property()
            except Exception:
                pass
            event = {
                "frameCode": data.get("frameCode"),
                "generateTime": data.get("generateTime"),
                "targetTemperature": data.get("targetTemperature"),
                "settingTemperature": data.get("settingTemperature"),
                "inTemperature": data.get("inTemperature"),
                "outTemperature": data.get("outTemperature"),
                "pt100Temperature": data.get("pt100Temperature"),
                "sensorAverageTemperature": data.get("sensorAverageTemperature"),
                "speed": data.get("speed"),
                "force": data.get("force"),
                "viscosity": data.get("viscosity"),
                "averageViscosity": data.get("averageViscosity"),
                "request_time": report_request.request_time,
                "timestamp": datetime.now().isoformat(),
                "reactor_id": self._frame_to_reactor_id.get(int(data.get("frameCode", 0))) if str(data.get("frameCode", "")).isdigit() else None,
            }

            base_dir = Path(__file__).resolve().parents[3] / "unilabos_data"
            base_dir.mkdir(parents=True, exist_ok=True)
            out_file = base_dir / "temperature_cutoff_events.json"
            try:
                existing = json.loads(out_file.read_text(encoding="utf-8")) if out_file.exists() else []
                if not isinstance(existing, list):
                    existing = []
            except Exception:
                existing = []
            existing.append(event)
            out_file.write_text(json.dumps(existing, ensure_ascii=False, indent=2), encoding="utf-8")

            if hasattr(self, "_ros_node") and self._ros_node is not None:
                ns = self._ros_node.namespace
                topics = {
                    "targetTemperature": f"{ns}/metrics/temperature_cutoff/target_temperature",
                    "settingTemperature": f"{ns}/metrics/temperature_cutoff/setting_temperature",
                    "inTemperature": f"{ns}/metrics/temperature_cutoff/in_temperature",
                    "outTemperature": f"{ns}/metrics/temperature_cutoff/out_temperature",
                    "pt100Temperature": f"{ns}/metrics/temperature_cutoff/pt100_temperature",
                    "sensorAverageTemperature": f"{ns}/metrics/temperature_cutoff/sensor_average_temperature",
                    "speed": f"{ns}/metrics/temperature_cutoff/speed",
                    "force": f"{ns}/metrics/temperature_cutoff/force",
                    "viscosity": f"{ns}/metrics/temperature_cutoff/viscosity",
                    "averageViscosity": f"{ns}/metrics/temperature_cutoff/average_viscosity",
                }
                for k, t in topics.items():
                    v = data.get(k)
                    if v is not None:
                        pub = self._ros_node.create_publisher(Float64, t, 10)
                        pub.publish(convert_to_ros_msg(Float64, float(v)))

                evt_pub = self._ros_node.create_publisher(String, f"{ns}/events/temperature_cutoff", 10)
                evt_pub.publish(convert_to_ros_msg(String, json.dumps(event, ensure_ascii=False)))

            return {"processed": True, "frame": data.get("frameCode")}
        except Exception as e:
            return {"processed": False, "error": str(e)}

    def liquid_feeding_beaker(
        self,
        assign_material_name: str = "BAPP",
        temperature: float = 25.00,
        titration_type: Literal["NO", "YES"] = "NO",
        torque_variation: Literal["NO", "YES"] = "NO",
        time: str = "0",
        volume: str = "350",
        temperature2: float | None = 0,
        time2: float | None = -1,
    ):
        """液体进料-烧杯

        Args:
            volume[分液质量(g)]: 分液质量(g)
            assign_material_name[烧杯名称]: 烧杯名称
            time[观察时间(分钟)]: 观察时间(分钟)
            torque_variation[是否观察]: 是否观察，NO=否，YES=是
            titration_type[是否滴定]: 是否滴定，NO=否，YES=是
            temperature[温度(℃)]: 温度设定(C)
            temperature2[变温温度(℃)]: 启用观察且变温时间大于 0 时的目标温度，默认 0 ℃
            time2[变温时间(分钟)]: 从观察开始到启动变温的分钟数，默认 -1，小于等于 0 时不变温
        """
        # 参数映射
        titration_map = {"NO": "1", "YES": "2", "1": "1", "2": "2"}
        torque_map = {"NO": "1", "YES": "2", 1: "1", 2: "2", "1": "1", "2": "2"}

        mapped_titration_type = titration_map.get(str(titration_type), "1")
        mapped_torque_variation = int(torque_map.get(str(torque_variation), "1"))
        change_params = _observation_temperature_change(mapped_torque_variation, temperature2, time2)

        material_id = self._resolve_material_id(assign_material_name)
        self.append_to_workflow_sequence('{"web_workflow_name": "liquid_feeding_beaker"}')

        if isinstance(temperature, str):
            temperature = float(temperature)

        liquid_step_id = self.workflow_step_ids["liquid_feeding_beaker"]["liquid"]
        observe_step_id = self.workflow_step_ids["liquid_feeding_beaker"]["observe"]

        params = {
            "param_values": {
                liquid_step_id: {
                    self.action_names["liquid_feeding_beaker"]["liquid"]: [
                        {"m": 0, "n": 2, "Key": "volume", "Value": volume},
                        {"m": 0, "n": 2, "Key": "assignMaterialName", "Value": material_id},
                        {"m": 0, "n": 2, "Key": "titrationType", "Value": mapped_titration_type}
                    ]
                },
                observe_step_id: {
                    self.action_names["liquid_feeding_beaker"]["observe"]: [
                        {"m": 1, "n": 0, "Key": "time", "Value": time},
                        {"m": 1, "n": 0, "Key": "torqueVariation", "Value": str(mapped_torque_variation)},
                        {"m": 1, "n": 0, "Key": "temperature", "Value": f"{temperature:.2f}"},
                        *change_params,
                    ]
                }
            }
        }

        self.pending_task_params.append(params)
        print(f"成功添加液体进料-烧杯参数: volume={volume}μL, material={assign_material_name}->ID:{material_id}")
        print(f"当前队列长度: {len(self.pending_task_params)}")
        return json.dumps({"suc": True})

    def drip_back(
        self,
        assign_material_name: str,
        volume: str,
        temperature: float = 25.00,
        titration_type: Literal["NO", "YES"] = "NO",
        torque_variation: Literal["NO", "YES"] = "YES",
        time: str = "90"
    ):
        """滴回去

        Args:
            assign_material_name[物料名称]: 物料名称(液体种类)
            volume[分液体积（ml）]: 分液体积（ml）
            titration_type[是否滴定]: 是否滴定，NO=否，YES=是
            time[观察时间(分钟)]: 观察时间(分钟)
            torque_variation[是否观察]: 是否观察，NO=否，YES=是
            temperature[温度(℃)]: 温度(C)
        """
        # 参数映射
        titration_map = {"NO": "1", "YES": "2", "1": "1", "2": "2"}
        torque_map = {"NO": "1", "YES": "2", 1: "1", 2: "2", "1": "1", "2": "2"}

        mapped_titration_type = titration_map.get(str(titration_type), "1")
        mapped_torque_variation = int(torque_map.get(str(torque_variation), "1"))

        material_id = self._resolve_material_id(assign_material_name)
        self.append_to_workflow_sequence('{"web_workflow_name": "drip_back"}')

        if isinstance(temperature, str):
            temperature = float(temperature)

        liquid_step_id = self.workflow_step_ids["drip_back"]["liquid"]
        observe_step_id = self.workflow_step_ids["drip_back"]["observe"]

        params = {
            "param_values": {
                liquid_step_id: {
                    self.action_names["drip_back"]["liquid"]: [
                        {"m": 0, "n": 1, "Key": "titrationType", "Value": mapped_titration_type},
                        {"m": 0, "n": 1, "Key": "assignMaterialName", "Value": material_id},
                        {"m": 0, "n": 1, "Key": "volume", "Value": volume}
                    ]
                },
                observe_step_id: {
                    self.action_names["drip_back"]["observe"]: [
                        {"m": 1, "n": 0, "Key": "time", "Value": time},
                        {"m": 1, "n": 0, "Key": "torqueVariation", "Value": str(mapped_torque_variation)},
                        {"m": 1, "n": 0, "Key": "temperature", "Value": f"{temperature:.2f}"}
                    ]
                }
            }
        }

        self.pending_task_params.append(params)
        print(f"成功添加滴回去参数: material={assign_material_name}->ID:{material_id}, volume={volume}μL")
        print(f"当前队列长度: {len(self.pending_task_params)}")
        return json.dumps({"suc": True})

    def add_time_constraint(
        self,
        duration: int,
        start_step_key: str = "",
        end_step_key: str = "",
        start_point: int = 0,
        end_point: int = 0
    ):
        """添加时间约束

        Args:
            duration: 时间(秒)
            start_step_key: 起点步骤Key (可选, 默认为空则自动选择)
            end_step_key: 终点步骤Key (可选, 默认为空则自动选择)
            start_point: 起点计时点 (Start=0, End=1)
            end_point: 终点计时点 (Start=0, End=1)
        """
        # 参数映射
        point_map = {"Start": 0, "End": 1, 0: 0, 1: 1, "0": 0, "1": 1}

        mapped_start_point = point_map.get(start_point, 0)
        mapped_end_point = point_map.get(end_point, 0)

       # 注意:此方法应在添加完起点工作流后,添加终点工作流前调用


        current_count = len(self._cached_workflow_sequence)
        if current_count == 0:
            print("⚠️ 无法添加时间约束:当前没有工作流")
            return

        start_index = current_count - 1
        end_index = current_count # 指向下一个即将添加的工作流

        constraint = {
            "start_index": start_index,
            "start_step_key": start_step_key,
            "end_index": end_index,
            "end_step_key": end_step_key,
            "duration": duration,
            "start_point": mapped_start_point,
            "end_point": mapped_end_point
        }
        self.pending_time_constraints.append(constraint)
        print(f"已添加时间约束: Workflow[{start_index}].{start_step_key} -> Workflow[{end_index}].{end_step_key} ({duration}s)")
        return json.dumps({"suc": True})

    # ==================== 工作流管理方法 ====================

    def get_workflow_sequence(self) -> List[str]:
        """获取当前工作流执行顺序

        Returns:
            工作流名称列表
        """
        id_to_name = {workflow_id: name for name, workflow_id in self.workflow_mappings.items()}
        workflow_names = []
        # 使用内部缓存的列表,而不是属性(属性返回 JSON 字符串)
        for workflow_id in self._cached_workflow_sequence:
            workflow_name = id_to_name.get(workflow_id, workflow_id)
            workflow_names.append(workflow_name)
        return workflow_names

    @not_action
    def sync_workflow_sequence_from_bioyond(self) -> dict:
        """从 Bioyond 系统同步工作流序列

        查询 Bioyond 系统中的工作流列表,并更新本地 workflow_sequence

        Returns:
            dict: 包含同步结果的字典
                - success: bool, 是否成功
                - workflows: list, 工作流列表
                - message: str, 结果消息
        """
        try:
            print(f"[同步工作流序列] 开始从 Bioyond 系统查询工作流...")

            # 检查 hardware_interface 是否可用
            if not hasattr(self, 'hardware_interface') or self.hardware_interface is None:
                error_msg = "hardware_interface 未初始化"
                print(f"❌ [同步工作流序列] {error_msg}")
                return {
                    "success": False,
                    "workflows": [],
                    "message": error_msg
                }

            # 查询所有工作流
            query_params = json.dumps({})
            print(f"[同步工作流序列] 调用 hardware_interface.query_workflow...")
            workflows_data = self.hardware_interface.query_workflow(query_params)

            print(f"[同步工作流序列] 查询返回数据: {workflows_data}")

            if not workflows_data:
                error_msg = "未能从 Bioyond 系统获取工作流数据(返回为空)"
                print(f"⚠️ [同步工作流序列] {error_msg}")
                return {
                    "success": False,
                    "workflows": [],
                    "message": error_msg
                }

            # 获取工作流列表 - Bioyond API 返回的字段是 items,不是 list
            workflow_list = workflows_data.get("items", workflows_data.get("list", []))
            print(f"[同步工作流序列] 从 Bioyond 查询到 {len(workflow_list)} 个工作流")

            if len(workflow_list) == 0:
                warning_msg = "Bioyond 系统中暂无工作流"
                print(f"⚠️ [同步工作流序列] {warning_msg}")
                # 清空缓存
                self._cached_workflow_sequence = []
                return {
                    "success": True,
                    "workflows": [],
                    "message": warning_msg
                }

            # 清空当前序列
            workflow_ids = []

            # 构建结果
            synced_workflows = []
            for workflow in workflow_list:
                workflow_id = workflow.get("id")
                workflow_name = workflow.get("name")
                workflow_status = workflow.get("status")  # 工作流状态

                print(f"  - 工作流: {workflow_name} (ID: {workflow_id[:8] if workflow_id else 'N/A'}..., 状态: {workflow_status})")

                synced_workflows.append({
                    "id": workflow_id,
                    "name": workflow_name,
                    "status": workflow_status,
                    "createTime": workflow.get("createTime"),
                    "updateTime": workflow.get("updateTime")
                })

                # 添加所有工作流 ID 到执行序列
                if workflow_id:
                    workflow_ids.append(workflow_id)

            # 更新缓存
            self._cached_workflow_sequence = workflow_ids

            success_msg = f"成功同步 {len(synced_workflows)} 个工作流到本地序列"
            print(f"✅ [同步工作流序列] {success_msg}")
            print(f"[同步工作流序列] 当前 workflow_sequence: {self._cached_workflow_sequence}")

            return {
                "success": True,
                "workflows": synced_workflows,
                "message": success_msg
            }

        except Exception as e:
            error_msg = f"从 Bioyond 同步工作流序列失败: {e}"
            print(f"❌ [同步工作流序列] {error_msg}")
            import traceback
            traceback.print_exc()
            return {
                "success": False,
                "workflows": [],
                "message": error_msg
            }

    @not_action
    def workflow_step_query(self, workflow_id: str) -> dict:
        """查询工作流步骤参数

        Args:
            workflow_id: 工作流ID

        Returns:
            工作流步骤参数字典
        """
        return self.hardware_interface.workflow_step_query(workflow_id)

    @not_action
    def create_order(self, json_str: str) -> dict:
        """创建订单

        Args:
            json_str: 订单参数的JSON字符串

        Returns:
            创建结果
        """
        return self.hardware_interface.create_order(json_str)

    @not_action
    def clear_workflows(self):
        """清空缓存的工作流序列和参数"""
        self._cached_workflow_sequence = []
        self.pending_time_constraints = []
        print("已清空工作流序列缓存和时间约束队列")

    def _list_merged_workflows(self) -> list[dict]:
        result = self._post_project_api("/api/lims/workflow/work-flow-list", {"includeDetail": False, "type": 0})
        if result.get("code") != 1:
            raise ValueError(f"查询工作流列表失败: {result.get('message')}")
        workflows = result.get("data")
        if isinstance(workflows, dict):
            workflows = workflows.get("items")
        if not isinstance(workflows, list):
            raise ValueError("工作流列表格式异常")
        return workflows

    @staticmethod
    def _deletable_workflow_ids(workflows: list[dict]) -> set[str]:
        allowed = set()
        blocked = set()
        for workflow in workflows:
            if workflow.get("id"):
                workflow_id = str(workflow["id"])
                source = workflow.get("source")
                if isinstance(source, str) and source.strip() and source.strip() != "奔曜科技":
                    allowed.add(workflow_id)
                else:
                    blocked.add(workflow_id)
        return allowed - blocked

    @not_action
    def clean_all_server_workflows(self) -> Dict[str, Any]:
        """
        清理服务端 merge 出来的历史工作流（数量过多会拖慢 Bioyond 排程初始化）

        仅适用于反应站：反应站的 merge 工作流都是 type=0，核心子工作流是 type=2；
        配液站的 type=0 是它自己的核心工作流，不能调用。

        保留：
        - 来源为奔曜科技或来源未确认的工作流
        - 配置 workflow_mappings 里的核心子工作流（服务端也会忽略，这里再兜一层）
        - 未结束订单（order-list 状态不是 80/90）正在使用的工作流，避免 unilab 重启时 Bioyond 还在跑实验
        订单列表查询失败时整个跳过，不在无法确认的情况下删除。
        """
        try:
            workflows = self._list_merged_workflows()
            deletable_ids = self._deletable_workflow_ids(workflows)

            orders = self.hardware_interface.order_query(json.dumps({
                "timeType": "", "beginTime": "", "endTime": "", "status": "", "filter": "",
                "skipCount": 0, "pageCount": 200, "sorting": "",
            }))
            if not isinstance(orders, dict) or "items" not in orders:
                return {"code": 0, "message": "查询订单列表失败，无法确认哪些工作流在用，跳过清理", "timestamp": int(time.time())}
            in_use_names = {
                o.get("workflowName") for o in orders["items"]
                if o.get("status") not in self.ORDER_LIST_FINISHED_STATUS
            }

            core_ids = set(self.bioyond_config.get("workflow_mappings", {}).values())
            to_delete = [
                str(wf["id"]) for wf in workflows
                if str(wf.get("id")) in deletable_ids and wf["id"] not in core_ids and wf.get("name") not in in_use_names
            ]
            kept_in_use = [wf.get("name") for wf in workflows if wf.get("name") in in_use_names]
            if not to_delete:
                return {"code": 1, "message": f"无需清理（在用 {len(kept_in_use)} 个）", "deleted": 0, "kept_in_use": kept_in_use,
                        "timestamp": int(time.time())}

            # 分批删除，删完以列表复查为准（接口返回成功不代表一定删掉）
            failed_batches = []
            for i in range(0, len(to_delete), 50):
                batch = to_delete[i:i + 50]
                if self.hard_delete_merged_workflows(batch).get("code") != 1:
                    failed_batches.append(i // 50)

            remaining_ids = {str(wf["id"]) for wf in self._list_merged_workflows()}
            deleted = sum(1 for wid in to_delete if wid not in remaining_ids)
            message = f"清理 merge 工作流：删除 {deleted}/{len(to_delete)} 个，保留在用 {len(kept_in_use)} 个"
            if failed_batches:
                message += f"，失败批次 {failed_batches}"
            return {"code": 1 if deleted == len(to_delete) else 0, "message": message, "deleted": deleted,
                    "kept_in_use": kept_in_use, "timestamp": int(time.time())}

        except Exception as e:
            print(f"❌ 清理工作流业务异常: {str(e)}")
            return {"code": 0, "message": str(e), "timestamp": int(time.time())}

    @not_action
    def hard_delete_merged_workflows(self, workflow_ids: List[str]) -> Dict[str, Any]:
        """
        调用新接口:硬删除合并后的工作流
        文档 3.38 的 DELETE /api/lims/order/workflows 不可用（2026-10-23 实测）：
        参数放 JSON body 时服务端读不到 apiKey（400 APIKey field is required），放 query 时 500。
        改用 /api/data/order/workflows?workFlowGuids=... 接口（不校验 apiKey），核心子工作流会被服务端忽略

        Args:
            workflow_ids: 要删除的工作流ID数组

        Returns:
            删除结果
        """
        try:
            if not isinstance(workflow_ids, list):
                raise ValueError("workflow_ids必须是字符串数组")

            if not workflow_ids:
                return {"code": 1, "message": "无需删除", "timestamp": int(time.time())}
            # 启动清理和下单失败回滚都在发起删除前重新核对来源。
            allowed = self._deletable_workflow_ids(self._list_merged_workflows())
            if any(workflow_id not in allowed for workflow_id in workflow_ids):
                return {"code": 0, "message": "包含奔曜科技流程或无法确认来源的流程，已跳过本批删除",
                        "timestamp": int(time.time())}

            # 使用新 Endpoint: /api/data/order/workflows
            endpoint = "/api/data/order/workflows"
            url = f"{self.hardware_interface.host}{endpoint}"

            print(f"\n📤 硬删除请求 (Query Param): {url}")
            print(f"IDs count: {len(workflow_ids)}")

            # 使用 requests 的 params 传递数组，会生成 workFlowGuids=id1&workFlowGuids=id2 的形式
            params = {"workFlowGuids": workflow_ids}

            response = requests.delete(
                url,
                params=params,
                timeout=60
            )

            # HTTP 200 不代表删除成功，以响应体的 code 为准
            try:
                result = response.json()
            except ValueError:
                result = {}
            if response.status_code == 200 and result.get("code") == 1:
                print("✅ 删除请求成功")
                return {"code": 1, "message": "删除成功", "timestamp": int(time.time())}
            print(f"❌ 删除失败: status={response.status_code}, content={response.text}")
            return {"code": 0, "message": f"HTTP {response.status_code}: {response.text}", "timestamp": int(time.time())}

        except Exception as e:
            print(f"❌ 硬删除异常: {str(e)}")
            return {"code": 0, "message": str(e), "timestamp": int(time.time())}

    # ==================== 项目接口通用方法 ====================

    def _post_project_api(self, endpoint: str, data: Any) -> Dict[str, Any]:
        """项目接口通用POST调用

        参数:
            endpoint: 接口路径(例如 /api/lims/order/skip-titration-steps)
            data: 请求体中的 data 字段内容

        返回:
            dict: 服务端响应,失败时返回 {code:0,message,...}
        """
        request_data = {
            "apiKey": self.bioyond_config["api_key"],
            "requestTime": self.hardware_interface.get_current_time_iso8601(),
            "data": data
        }
        print(f"\n📤 项目POST请求: {self.hardware_interface.host}{endpoint}")
        print(json.dumps(request_data, indent=4, ensure_ascii=False))
        try:
            response = requests.post(
                f"{self.hardware_interface.host}{endpoint}",
                json=request_data,
                headers={"Content-Type": "application/json"},
                timeout=30
            )
            result = response.json()
            if result.get("code") == 1:
                print("✅ 请求成功")
            else:
                print(f"❌ 请求失败: {result.get('message','未知错误')}")
            return result
        except json.JSONDecodeError:
            print("❌ 非JSON响应")
            return {"code": 0, "message": "非JSON响应", "timestamp": int(time.time())}
        except requests.exceptions.Timeout:
            print("❌ 请求超时")
            return {"code": 0, "message": "请求超时", "timestamp": int(time.time())}
        except requests.exceptions.RequestException as e:
            print(f"❌ 网络异常: {str(e)}")
            return {"code": 0, "message": str(e), "timestamp": int(time.time())}

    def _delete_project_api(self, endpoint: str, data: Any) -> Dict[str, Any]:
        """项目接口通用DELETE调用

        参数:
            endpoint: 接口路径(例如 /api/lims/order/workflows)
            data: 请求体中的 data 字段内容

        返回:
            dict: 服务端响应,失败时返回 {code:0,message,...}
        """
        request_data = {
            "apiKey": self.bioyond_config["api_key"],
            "requestTime": self.hardware_interface.get_current_time_iso8601(),
            "data": data
        }
        print(f"\n📤 项目DELETE请求: {self.hardware_interface.host}{endpoint}")
        print(json.dumps(request_data, indent=4, ensure_ascii=False))
        try:
            # 使用 requests.request 显式发送 Body，避免 requests.delete 可能的兼容性问题
            response = requests.request(
                "DELETE",
                f"{self.hardware_interface.host}{endpoint}",
                data=json.dumps(request_data),
                headers={"Content-Type": "application/json"},
                timeout=30
            )

            try:
                result = response.json()
            except json.JSONDecodeError:
                print(f"❌ 非JSON响应: {response.text}")
                return {"code": 0, "message": "非JSON响应", "timestamp": int(time.time())}

            if result.get("code") == 1:
                print("✅ 请求成功")
            else:
                # 尝试提取详细错误信息 (兼容 Abp 等框架的 error 结构)
                msg = result.get('message')
                if not msg:
                    error_obj = result.get('error', {})
                    if isinstance(error_obj, dict):
                        msg = error_obj.get('message')
                        details = error_obj.get('details')
                        if details:
                            msg = f"{msg}: {details}"

                if not msg:
                    msg = f"未知错误 (Status: {response.status_code})"

                print(f"❌ 请求失败: {msg}")
                # 打印完整返回以供调试
                print(f"服务端返回: {json.dumps(result, ensure_ascii=False)}")

            return result

        except requests.exceptions.Timeout:
            print("❌ 请求超时")
            return {"code": 0, "message": "请求超时", "timestamp": int(time.time())}
        except requests.exceptions.RequestException as e:
            print(f"❌ 网络异常: {str(e)}")
            return {"code": 0, "message": str(e), "timestamp": int(time.time())}

    # ==================== 工作流执行核心方法 ====================

    @not_action
    def process_web_workflows(self, web_workflow_json: str) -> List[Dict[str, str]]:
        """处理网页工作流列表

        Args:
            web_workflow_json: JSON 格式的网页工作流列表

        Returns:
            List[Dict[str, str]]: 包含工作流 ID 和名称的字典列表
        """
        try:
            web_workflow_data = json.loads(web_workflow_json)
            web_workflow_list = web_workflow_data.get("web_workflow_list", [])
            workflows_result = []
            for name in web_workflow_list:
                workflow_id = self.workflow_mappings.get(name, "")
                if not workflow_id:
                    print(f"警告:未找到工作流名称 {name} 对应的 ID")
                    continue
                workflows_result.append({"id": workflow_id, "name": name})
            print(f"process_web_workflows 输出: {workflows_result}")
            return workflows_result
        except json.JSONDecodeError as e:
            print(f"错误:无法解析 web_workflow_json: {e}")
            return []
        except Exception as e:
            print(f"错误:处理工作流失败: {e}")
            return []

    def _build_workflows_with_parameters(self, workflows_result: list) -> list:
        """
        构建带参数的工作流列表

        Args:
            workflows_result: 处理后的工作流列表(应为包含 id 和 name 的字典列表)

        Returns:
            符合新接口格式的工作流参数结构
        """
        workflows_with_params = []
        total_params = 0
        successful_params = 0
        failed_params = []

        for idx, workflow_info in enumerate(workflows_result):
            if not isinstance(workflow_info, dict):
                print(f"错误:workflows_result[{idx}] 不是字典,而是 {type(workflow_info)}: {workflow_info}")
                continue
            workflow_id = workflow_info.get("id")
            if not workflow_id:
                print(f"警告:workflows_result[{idx}] 缺少 'id' 键")
                continue
            workflow_name = workflow_info.get("name", "")
            # print(f"\n🔧 处理工作流 [{idx}]: {workflow_name} (ID: {workflow_id})")

            if idx >= len(self.pending_task_params):
                # print(f"   ⚠️ 无对应参数,跳过")
                workflows_with_params.append({"id": workflow_id})
                continue

            param_data = self.pending_task_params[idx]
            param_values = param_data.get("param_values", {})
            if not param_values:
                # print(f"   ⚠️ 参数为空,跳过")
                workflows_with_params.append({"id": workflow_id})
                continue

            step_parameters = {}
            for step_id, actions_dict in param_values.items():
                # print(f"   📍 步骤ID: {step_id}")
                for action_name, param_list in actions_dict.items():
                    # print(f"      🔹 模块: {action_name}, 参数数量: {len(param_list)}")
                    if step_id not in step_parameters:
                        step_parameters[step_id] = {}
                    if action_name not in step_parameters[step_id]:
                        step_parameters[step_id][action_name] = []
                    for param_item in param_list:
                        param_key = param_item.get("Key", "")
                        param_value = param_item.get("Value", "")
                        total_params += 1
                        step_parameters[step_id][action_name].append({
                            "Key": param_key,
                            "DisplayValue": param_value,
                            "Value": param_value
                        })
                        successful_params += 1
                        # print(f"         ✓ {param_key} = {param_value}")

            workflows_with_params.append({
                "id": workflow_id,
                "stepParameters": step_parameters
            })

        self._print_mapping_stats(total_params, successful_params, failed_params)
        return workflows_with_params

    def _print_mapping_stats(self, total: int, success: int, failed: list):
        """打印参数映射统计"""
        print(f"\n{'='*20} 参数映射统计 {'='*20}")
        print(f"📊 总参数数量: {total}")
        print(f"✅ 成功映射: {success}")
        print(f"❌ 映射失败: {len(failed)}")
        if not failed:
            print("🎉 成功映射所有参数！")
        else:
            print(f"⚠️ 失败的参数: {', '.join(failed)}")
        success_rate = (success/total*100) if total > 0 else 0
        print(f"📈 映射成功率: {success_rate:.1f}%")
        print("="*60)

    def _create_error_result(self, error_msg: str, step: str) -> str:
        """创建统一的错误返回格式"""
        print(f"❌ {error_msg}")
        return json.dumps({
            "success": False,
            "error": f"process_and_execute_workflow: {error_msg}",
            "method": "process_and_execute_workflow",
            "step": step
        })

    @not_action
    def merge_workflow_with_parameters(self, json_str: str) -> dict:
        """
        调用新接口:合并工作流并传递参数

        Args:
            json_str: JSON格式的字符串,包含:
                - name: 工作流名称
                - workflows: [{"id": "工作流ID", "stepParameters": {...}}]

        Returns:
            合并后的工作流信息
        """
        try:
            data = json.loads(json_str)

            # 在工作流名称后面添加时间戳,避免重复
            if "name" in data and data["name"]:
                timestamp = self.hardware_interface.get_current_time_iso8601().replace(":", "-").replace(".", "-")
                original_name = data["name"]
                data["name"] = f"{original_name}_{timestamp}"
                print(f"🕒 工作流名称已添加时间戳: {original_name} -> {data['name']}")

            request_data = {
                "apiKey": self.bioyond_config["api_key"],
                "requestTime": self.hardware_interface.get_current_time_iso8601(),
                "data": data
            }
            print(f"\n📤 发送合并请求:")
            print(f"   工作流名称: {data.get('name')}")
            print(f"   子工作流数量: {len(data.get('workflows', []))}")

            # 打印完整的POST请求内容
            print(f"\n🔍 POST请求详细内容:")
            print(f"   URL: {self.hardware_interface.host}/api/lims/workflow/merge-workflow-with-parameters")
            print(f"   Headers: {{'Content-Type': 'application/json'}}")
            print(f"   Request Data:")
            print(f"   {json.dumps(request_data, indent=4, ensure_ascii=False)}")
            #
            response = requests.post(
                f"{self.hardware_interface.host}/api/lims/workflow/merge-workflow-with-parameters",
                json=request_data,
                headers={"Content-Type": "application/json"},
                timeout=30
            )

            # # 打印响应详细内容
            # print(f"\n📥 POST响应详细内容:")
            # print(f"   状态码: {response.status_code}")
            # print(f"   响应头: {dict(response.headers)}")
            # print(f"   响应体: {response.text}")
            # #
            try:
                result = response.json()
                # #
                # print(f"\n📋 解析后的响应JSON:")
                # print(f"   {json.dumps(result, indent=4, ensure_ascii=False)}")
                # #
            except json.JSONDecodeError:
                print(f"❌ 服务器返回非 JSON 格式响应: {response.text}")
                return None

            if result.get("code") == 1:
                print(f"✅ 工作流合并成功(带参数)")
                return result.get("data", {})
            else:
                error_msg = result.get('message', '未知错误')
                print(f"❌ 工作流合并失败: {error_msg}")
                return None

        except requests.exceptions.Timeout:
            print(f"❌ 合并工作流请求超时")
            return None
        except requests.exceptions.RequestException as e:
            print(f"❌ 合并工作流网络异常: {str(e)}")
            return None
        except json.JSONDecodeError as e:
            print(f"❌ 合并工作流响应解析失败: {str(e)}")
            return None
        except Exception as e:
            print(f"❌ 合并工作流异常: {str(e)}")
            return None

    def _validate_and_refresh_workflow_if_needed(self, workflow_name: str) -> bool:
        """验证工作流ID是否有效,如果无效则重新合并

        Args:
            workflow_name: 工作流名称

        Returns:
            bool: 验证或刷新是否成功
        """
        print(f"\n🔍 验证工作流ID有效性...")
        if not self._cached_workflow_sequence:
            print(f"   ⚠️ 工作流序列为空,需要重新合并")
            return False
        first_workflow_id = self._cached_workflow_sequence[0]
        try:
            structure = self.workflow_step_query(first_workflow_id)
            if structure:
                print(f"   ✅ 工作流ID有效")
                return True
            else:
                print(f"   ⚠️ 工作流ID已过期,需要重新合并")
                return False
        except Exception as e:
            print(f"   ❌ 工作流ID验证失败: {e}")
            print(f"   💡 将重新合并工作流")
            return False

    # test3 固定配方（与 PAA 投料计算器默认值一致）
    TEST3_AMINE_EQ = {"ODA": 0.7, "MPDA": 0.25, "SIDA": 0.05}
    TEST3_ANHYDRIDE_AMINE_RATIO = 0.95
    TEST3_SOLID_PERCENT = 19.0
    TEST3_PGME_FRACTION_PERCENT = 15.0

    def run_paa_test3(
        self,
        reactor_material: str,
        oda_beaker: str,
        mpda_beaker: str,
        sida_vial: str,
        btda_solid_vial: str,
        titration_material: str,
        nmp_vial: str,
        pgme_solvent: str,
        oda_solution_mass: float,
        oda_solution_volume: float,
        mpda_solution_mass: float,
        mpda_solution_volume: float,
        supplement_solid_mass: float,
        supplement_volume: float,
        btda_theory_mass: float = 8.379,
        sida_temperature: float = -10.0,
    ) -> str:
        """test3 聚酰亚胺投料（固定流程）

        内置 PAA 投料计算器，按固定配方（ODA/MPDA/SIDA 当量 0.7/0.25/0.05、酐胺比 0.95、固含量 19%、PGME 15%）
        算出各步投料量，依次加入 反应器放入 → 烧杯×2 → SIDA → BTDA 固体 → 二酐补充液滴定 → NMP 补充液 → PGME → 反应器取出，
        并下单执行。滴定与 NMP 补充液公式中的 BTDA 实际投入质量自动引用固体投料后的称重结果。

        Args:
            reactor_material[反应器物料]: 反应器放入的物料名称，如 BTDADD
            oda_beaker[ODA溶液烧杯]: ODA 溶液烧杯的物料名称，如 ODA_NMP
            mpda_beaker[MPDA溶液烧杯]: MPDA 溶液烧杯的物料名称，如 MPDA_NMP
            sida_vial[SIDA小瓶]: SIDA 小瓶的物料名称，如 SIDA
            btda_solid_vial[BTDA固体小瓶]: BTDA 固体小瓶的物料名称，如 BTDA3
            titration_material[二酐补充液物料]: 二酐补充液（滴定）的物料名称，如 BTDADD
            nmp_vial[NMP补充液小瓶]: NMP 补充液小瓶的物料名称，如 NMP2
            pgme_solvent[PGME溶剂]: PGME 溶剂的物料名称，如 PGME
            oda_solution_mass[ODA配液固体质量(g)]: ODA 溶液的配液固体质量(g)
            oda_solution_volume[ODA配液定容体积(ml)]: ODA 溶液的配液定容体积(ml)
            mpda_solution_mass[MPDA配液固体质量(g)]: MPDA 溶液的配液固体质量(g)
            mpda_solution_volume[MPDA配液定容体积(ml)]: MPDA 溶液的配液定容体积(ml)
            supplement_solid_mass[二酐补充液固体质量(g)]: BTDA 补充液的固体质量(g)
            supplement_volume[二酐补充液定容体积(ml)]: BTDA 补充液的定容体积(ml)
            btda_theory_mass[BTDA理论投料质量(g)]: BTDA 理论投料质量(g)，默认 8.379
            sida_temperature[SIDA投料温度(℃)]: SIDA 投料步骤的温度(℃)，默认 -10

        Returns:
            JSON 字符串：计算结果、各步参数与任务创建结果
        """
        # 按当前库存刷新名称缓存并逐个确认：物料刚移除/刚放入（含板上小瓶）时缓存可能过期，
        # 不先确认的话会带着已出库的 ID 去下单，Bioyond 才报"物料不存在库存"
        self.hardware_interface.refresh_material_cache()
        material_names = {
            "反应器物料": reactor_material, "ODA溶液烧杯": oda_beaker, "MPDA溶液烧杯": mpda_beaker,
            "SIDA小瓶": sida_vial, "BTDA固体小瓶": btda_solid_vial, "二酐补充液物料": titration_material,
            "NMP补充液小瓶": nmp_vial, "PGME溶剂": pgme_solvent,
        }
        cache = self.hardware_interface.material_cache
        duplicates = getattr(self.hardware_interface, "material_name_duplicates", {})
        missing = [f"{label}「{name}」" for label, name in material_names.items() if name not in cache]
        ambiguous = [f"{label}「{name}」({len(duplicates[name])} 个)" for label, name in material_names.items() if name in duplicates]
        if missing or ambiguous:
            problems = []
            if missing:
                problems.append(f"不在库存（未入库完成或名称有误）: {', '.join(missing)}")
            if ambiguous:
                problems.append(f"库存中有多个同名物料，无法确定使用哪一个: {', '.join(ambiguous)}")
            raise ValueError("；".join(problems))

        feed = compute_paa_feed(
            anhydrides=[{"name": "BTDA", "theory_mass": float(btda_theory_mass)}],
            amines=[
                {"name": "ODA", "eq": self.TEST3_AMINE_EQ["ODA"],
                 "solution_mass": float(oda_solution_mass), "solution_volume": float(oda_solution_volume)},
                {"name": "MPDA", "eq": self.TEST3_AMINE_EQ["MPDA"],
                 "solution_mass": float(mpda_solution_mass), "solution_volume": float(mpda_solution_volume)},
                {"name": "SIDA", "eq": self.TEST3_AMINE_EQ["SIDA"]},
            ],
            anhydride_amine_ratio=self.TEST3_ANHYDRIDE_AMINE_RATIO,
            solid_percent=self.TEST3_SOLID_PERCENT,
            supplement_anhydride="BTDA",
            supplement_solid_mass=float(supplement_solid_mass),
            supplement_volume=float(supplement_volume),
            pgme_fraction_percent=self.TEST3_PGME_FRACTION_PERCENT,
        )
        feed_vol = {a["name"]: a["feed_vol"] for a in feed["amines"]}
        formulas: Dict[str, str] = {}

        # 步骤顺序即 merge 后的子工作流顺序；公式里的 {{index-0-5}} 按这里的位置计算
        steps = [
            ("反应器放入", lambda: self.reactor_taken_in(
                assign_material_name=reactor_material, cutoff="9999999", temperature=-10.0)),
            ("ODA烧杯", lambda: self.liquid_feeding_beaker(
                assign_material_name=oda_beaker, temperature=-10.0, titration_type="NO", torque_variation="NO",
                time="0", volume=f"{feed_vol['ODA']:.3f}")),
            ("MPDA烧杯", lambda: self.liquid_feeding_beaker(
                assign_material_name=mpda_beaker, temperature=-10.0, titration_type="NO", torque_variation="NO",
                time="0", volume=f"{feed_vol['MPDA']:.3f}")),
            ("SIDA小瓶", lambda: self.liquid_feeding_vials_non_titration(
                assign_material_name=sida_vial, volume_formula=f"{feed_vol['SIDA']:.3f}", temperature=float(sida_temperature),
                titration_type="NO", torque_variation="NO", time="0")),
            ("BTDA固体", lambda: self.solid_feeding_vials(
                material_id="BTDA", assign_material_name=btda_solid_vial, temperature=-10.0, torque_variation="NO", time="0")),
            ("二酐补充液", lambda: self.liquid_feeding_titration(
                assign_material_name=titration_material, volume_formula=formulas["二酐补充液"], temperature=-10.0,
                titration_type="NO", torque_variation="NO", time="0")),
            ("NMP补充液", lambda: self.liquid_feeding_vials_non_titration(
                assign_material_name=nmp_vial, volume_formula=formulas["NMP补充液"], temperature=-10.0,
                titration_type="NO", torque_variation="YES", time="480")),
            ("PGME", lambda: self.liquid_feeding_solvents(
                assign_material_name=pgme_solvent, volume=f"{feed['pgme_vol']:.3f}", temperature=25.0,
                titration_type="NO", torque_variation="YES", time="480")),
            ("反应器取出", lambda: self.reactor_taken_out()),
        ]
        # BTDA 固体投料后的称重（m=0, n=5）即计算器中的 x
        btda_ref = f"{{{{{[label for label, _ in steps].index('BTDA固体')}-0-5}}}}"
        formulas["二酐补充液"] = anhydride_supplement_formula(feed, [btda_ref])
        formulas["NMP补充液"] = nmp_supplement_formula(feed, [btda_ref])

        # 清空残留序列，否则前面多出的步骤会让公式引用整体错位
        self.clear_workflows()
        self.pending_task_params = []
        try:
            for _, add_step in steps:
                add_step()
            if len(self._cached_workflow_sequence) != len(steps) or len(self.pending_task_params) != len(steps):
                raise ValueError(
                    f"工作流序列数量异常（序列 {len(self._cached_workflow_sequence)}、参数 {len(self.pending_task_params)}，"
                    f"应为 {len(steps)}），公式引用会错位，已取消下单"
                )
        except Exception:
            self.clear_workflows()
            self.pending_task_params = []
            raise

        task_name = f"test3_{datetime.now().strftime('%Y%m%d_%H%M%S')}"
        result = self.process_and_execute_workflow(workflow_name="test3", task_name=task_name)
        result_obj = json.loads(result) if isinstance(result, str) else result
        return json.dumps({
            "success": bool(result_obj.get("success")),
            "task_name": task_name,
            "feed_volumes_ml": {
                "ODA": round(feed_vol["ODA"], 3), "MPDA": round(feed_vol["MPDA"], 3),
                "SIDA": round(feed_vol["SIDA"], 3), "PGME": round(feed["pgme_vol"], 3),
            },
            "formulas": formulas,
            "warnings": feed["warnings"],
            "result": result_obj,
        }, ensure_ascii=False)

    def process_and_execute_workflow(self, workflow_name: str, task_name: str) -> dict:
        """
        一站式处理工作流程:解析网页工作流列表,合并工作流(带参数),然后发布任务

        Args:
            workflow_name: 合并后的工作流名称
            task_name: 任务名称

        Returns:
            任务创建结果
        """
        # 无论在哪一步失败(解析/合并/下单/异常),本次累积的序列和参数都作废,避免带进下一次实验
        try:
            return self._merge_and_create_order(workflow_name, task_name)
        finally:
            self._discard_pending_workflow("process_and_execute_workflow 结束")

    @not_action
    def on_unilab_task(self, task_id: str) -> None:
        """框架在每个动作执行前调用：换了一次工作流运行，就丢弃上一次没提交的残留步骤

        覆盖用户手动中止工作流、process_and_execute_workflow 没被执行到的情况
        """
        previous = getattr(self, "_current_unilab_task_id", None)
        self._current_unilab_task_id = task_id
        if previous is None or previous == task_id:
            return
        if self._cached_workflow_sequence or self.pending_task_params or self.pending_time_constraints:
            print(
                f"⚠️ 新工作流运行 {task_id[:8]} 开始，上一次运行 {previous[:8]} 有未提交的残留步骤"
                f"（序列 {len(self._cached_workflow_sequence)}、参数 {len(self.pending_task_params)}），已丢弃"
            )
            self._discard_pending_workflow("新工作流运行开始")

    @not_action
    def _discard_pending_workflow(self, reason: str) -> None:
        """清空本地累积的工作流序列、参数和时间约束（Bioyond 侧尚未合并，无需清理）"""
        self.pending_task_params = []
        self.clear_workflows()
        print(f"✅ 已清理 pending_task_params / workflow_sequence / 时间约束（{reason}）")

    @not_action
    def _merge_and_create_order(self, workflow_name: str, task_name: str) -> str:
        web_workflow_list = self.get_workflow_sequence()
        print(f"\n{'='*60}")
        print(f"📋 处理网页工作流列表: {web_workflow_list}")
        print(f"{'='*60}")

        web_workflow_json = json.dumps({"web_workflow_list": web_workflow_list})
        workflows_result = self.process_web_workflows(web_workflow_json)

        if not workflows_result:
            return self._create_error_result("处理网页工作流列表失败", "process_web_workflows")

        print(f"workflows_result 类型: {type(workflows_result)}")
        print(f"workflows_result 内容: {workflows_result}")

        workflows_with_params = self._build_workflows_with_parameters(workflows_result)

        # === 构建时间约束 (tcmBs) ===
        tcm_bs_list = []
        if self.pending_time_constraints:
            print(f"\n🔗 处理时间约束 ({len(self.pending_time_constraints)} 个)...")


            # 建立索引到名称的映射
            workflow_names_by_index = [w["name"] for w in workflows_result]

            # 默认步骤映射表
            DEFAULT_STEP_KEYS = {
                "Solid_feeding_vials": "feeding",
                "liquid_feeding_beaker": "liquid",
                "Liquid_feeding_vials(non-titration)": "liquid",
                "Liquid_feeding_solvents": "liquid",
                "Liquid_feeding(titration)": "liquid",
                "Drip_back": "liquid",
                "reactor_taken_in": "config"
            }

            for c in self.pending_time_constraints:
                try:
                    start_idx = c["start_index"]
                    end_idx = c["end_index"]

                    if start_idx >= len(workflow_names_by_index) or end_idx >= len(workflow_names_by_index):
                        print(f"   ❌ 约束索引越界: {start_idx} -> {end_idx} (总数: {len(workflow_names_by_index)})")
                        continue

                    start_wf_name = workflow_names_by_index[start_idx]
                    end_wf_name = workflow_names_by_index[end_idx]

                    # 辅助函数:根据名称查找 config 中的 key
                    def find_config_key(name):
                        # 1. 直接匹配
                        if name in self.workflow_step_ids:
                            return name
                        # 2. 尝试反向查找 WORKFLOW_TO_SECTION_MAP (如果需要)
                        # 3. 尝试查找 WORKFLOW_MAPPINGS 的 key (忽略大小写匹配或特定映射)

                        # 硬编码常见映射 (Web名称 -> Config Key)
                        mapping = {
                            "Solid_feeding_vials": "solid_feeding_vials",
                            "Liquid_feeding_vials(non-titration)": "liquid_feeding_vials_non_titration",
                            "Liquid_feeding_solvents": "liquid_feeding_solvents",
                            "Liquid_feeding(titration)": "liquid_feeding_titration",
                            "Drip_back": "drip_back"
                        }
                        return mapping.get(name, name)

                    start_config_key = find_config_key(start_wf_name)
                    end_config_key = find_config_key(end_wf_name)

                    # 查找 UUID
                    if start_config_key not in self.workflow_step_ids:
                        print(f"   ❌ 找不到工作流 {start_wf_name} (Key: {start_config_key}) 的步骤配置")
                        continue
                    if end_config_key not in self.workflow_step_ids:
                        print(f"   ❌ 找不到工作流 {end_wf_name} (Key: {end_config_key}) 的步骤配置")
                        continue

                    # 确定步骤 Key
                    start_key = c["start_step_key"]
                    if not start_key:
                        start_key = DEFAULT_STEP_KEYS.get(start_wf_name)
                        if not start_key:
                            print(f"   ❌ 未指定起点步骤Key且无默认值: {start_wf_name}")
                            continue

                    end_key = c["end_step_key"]
                    if not end_key:
                        end_key = DEFAULT_STEP_KEYS.get(end_wf_name)
                        if not end_key:
                            print(f"   ❌ 未指定终点步骤Key且无默认值: {end_wf_name}")
                            continue

                    start_step_id = self.workflow_step_ids[start_config_key].get(start_key)
                    end_step_id = self.workflow_step_ids[end_config_key].get(end_key)

                    if not start_step_id or not end_step_id:
                        print(f"   ❌ 无法解析步骤ID: {start_config_key}.{start_key} -> {end_config_key}.{end_key}")
                        continue

                    tcm_bs_list.append({
                        "startWorkflowIndex": start_idx,
                        "startStepId": start_step_id,
                        "startComparePoint": c["start_point"],
                        "endWorkflowIndex": end_idx,
                        "endStepId": end_step_id,
                        "endComparePoint": c["end_point"],
                        "ct": c["duration"],
                        "description": f"Constraint {start_idx}->{end_idx}"
                    })
                    print(f"   ✅ 添加约束: {start_wf_name}({start_key}) -> {end_wf_name}({end_key})")

                except Exception as e:
                    print(f"   ❌ 处理约束时出错: {e}")

        merge_data = {
            "name": workflow_name,
            "workflows": workflows_with_params,
            "tcmBs": tcm_bs_list
        }

        # print(f"\n🔄 合并工作流(带参数),名称: {workflow_name}")
        merged_workflow = self.merge_workflow_with_parameters(json.dumps(merge_data))

        if not merged_workflow:
            return self._create_error_result("合并工作流失败", "merge_workflow_with_parameters")

        workflow_id = merged_workflow.get("subWorkflows", [{}])[0].get("id", "")
        # print(f"\n📤 使用工作流创建任务: {workflow_name} (ID: {workflow_id})")

        order_params = [{
            "orderCode": f"task_{self.hardware_interface.get_current_time_iso8601()}",
            "orderName": task_name,
            "workFlowId": workflow_id,
            "borderNumber": 1,
            "paramValues": {}
        }]

        # 本地队列由 process_and_execute_workflow 的 finally 统一清理
        try:
            result = self.create_order(json.dumps(order_params))
        except Exception:
            self._delete_orphan_merged_workflow(workflow_id)
            raise
        if not result:
            self._delete_orphan_merged_workflow(workflow_id)
            return self._create_error_result("创建任务失败", "create_order")

        # print(f"\n✅ 任务创建成功: {result}")
        # print(f"\n✅ 任务创建成功")
        print(f"{'='*60}\n")

        # 返回结果,包含合并后的工作流数据和订单参数
        return json.dumps({
            "success": True,
            "result": result,
            "merged_workflow": merged_workflow,
            "order_params": order_params
        })

    @not_action
    def _delete_orphan_merged_workflow(self, workflow_id: str) -> None:
        """下单失败时删除 Bioyond 上刚合并出来、没有订单引用的工作流"""
        if not workflow_id:
            return
        result = self.hard_delete_merged_workflows([workflow_id])
        if result.get("code") == 1:
            print(f"✅ 已删除下单失败遗留的合并工作流 {workflow_id}")
        else:
            print(f"⚠️ 删除合并工作流 {workflow_id} 失败，将在下次启动时清理: {result.get('message')}")

    # ==================== 反应器操作接口 ====================

    def skip_titration_steps(self, preintake_id: str) -> Dict[str, Any]:
        """跳过当前正在进行的滴定步骤

        Args:
            preintake_id: 通量ID

        Returns:
            Dict[str, Any]: 服务器响应,包含状态码,消息和时间戳
        """
        try:
            return self._post_project_api("/api/lims/order/skip-titration-steps", preintake_id)
        except Exception as e:
            print(f"❌ 跳过滴定异常: {str(e)}")
            return {"code": 0, "message": str(e), "timestamp": int(time.time())}

    @not_action
    def set_reactor_temperature(self, reactor_id: int, temperature: float) -> str:
        """
        设置反应器温度

        Args:
            reactor_id: 反应器编号 (1-5)
            temperature: 目标温度 (°C)

        Returns:
            str: JSON 字符串,格式为 {"suc": True/False, "msg": "描述信息"}
        """
        if reactor_id not in range(1, 6):
            return json.dumps({"suc": False, "msg": "反应器编号必须在 1-5 之间"})

        try:
            payload = {
                "deviceTypeName": f"反应模块{chr(64 + reactor_id)}",  # 1->A, 2->B...
                "temperature": float(temperature)
            }
            resp = requests.post(
                f"{self.hardware_interface.host}/api/lims/device/set-reactor-temperatue",
                json=payload,
                headers={"Content-Type": "application/json"},
                timeout=10
            )
            if resp.status_code == 200:
                return json.dumps({"suc": True, "msg": "温度设置成功"})
            else:
                return json.dumps({"suc": False, "msg": f"温度设置失败,HTTP {resp.status_code}"})
        except Exception as e:
            return json.dumps({"suc": False, "msg": f"温度设置异常: {str(e)}"})
