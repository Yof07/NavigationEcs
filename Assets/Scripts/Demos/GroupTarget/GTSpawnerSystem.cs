using Unity.Burst;
using Unity.Entities;
using Unity.Transforms;
using UnityEngine;
using Unity.Mathematics;
using Unity.Collections;
using Unity.Rendering;
using Unity.Physics;

namespace Navigation.Demos
{
    /// <summary>
    /// GroupTarget场景的多代理生成系统
    /// 游戏启动后仅执行一次：将代理按同心圆排列生成，并为每个代理挂载
    /// ConstantTargetFollower，使其持续追踪玩家控制的目标球（TargetSphereMarker）
    /// </summary>
    [RequireMatchingQueriesForUpdate]
    [UpdateAfter(typeof(CheckObstaclesSystem))]
    [UpdateBefore(typeof(PathfindingRequestSystem))]
    partial struct GTSpawnerSystem : ISystem
    {
        /// <summary>防止重复生成的标志，OnUpdate只执行一次生成逻辑</summary>
        bool hasSpawned;

        //[BurstCompile]
        public void OnUpdate(ref SystemState state)
        {
            if (hasSpawned)
            {
                return;
            }

            // 按记录顺序排列、稍后统一执行的写命令队列
            EntityCommandBuffer ecb = new EntityCommandBuffer(Allocator.Temp);

            Entity agentPrefab = Entity.Null;

            // 从场景中读取由GTSpawner烘焙好的Prefab Entity引用
            foreach(var agentPrefHolder in SystemAPI.Query<GTAgentPrefabComponent>())
            {
                agentPrefab = agentPrefHolder.Value;
            }

            // Prefab未就绪时跳过，等下一帧再试
            if (agentPrefab == Entity.Null)
            {
                ecb.Dispose();
                return;
            }

            // 获取目标球Entity，用于设置ConstantTargetFollower.Target
            Entity sphere = SystemAPI.GetSingletonEntity<TargetSphereMarker>();

            // 调大停止距离，避免代理过于靠近目标球时互相挤压
            // 读组件出来，改副本，写回去，标准做法
            Agent ag = state.EntityManager.GetComponentData<Agent>(agentPrefab);
            ag.StoppingDistance = 3;
            ecb.SetComponent(agentPrefab, ag);

            // 出生Y取代理中心高度，避免陷入地面
            float spawnHeight = ag.Height * 0.5f;

            hasSpawned = true;

            // 环配置来自GTSpawner的Inspector数组，Baker烘成buffer
            // GetSingletonBuffer要求恰好只有一个实体持有DynamicBuffer
            DynamicBuffer<SpawnRing> rings = SystemAPI.GetSingletonBuffer<SpawnRing>();

            // 出生点过滤用的网格快照（本系统排在CheckObstacles之后，节点已扫过）
            Grid grid = default;
            LocalTransform gridTransform = default;

            foreach (var (gridComponent, gridLocalTransform) in SystemAPI.Query<Grid, LocalTransform>())
            {
                grid = gridComponent;
                gridTransform = gridLocalTransform;
            }

            DynamicBuffer<GridNodesBuffer> nodes = SystemAPI.GetSingletonBuffer<GridNodesBuffer>();

            for (int j = 0; j < rings.Length; j++)  // 逐圈
            {
                int radius = rings[j].Radius;
                int count = rings[j].Count;

                for (int i = 0; i < count; i++)    // 逐个代理
                {
                    // 将索引i均匀映射到 [0, 360) 度，用于圆周均布和HSV着色
                    float ang = (math.PI * 2) / count * i;  // 整圈均分，再取第i份
                    ang = math.degrees(ang);
                    ang = ang < 0 ? ang + 360 : ang;

                    // 用角度作为色相（H），生成彩虹色以区分不同代理
                    float3 newColor = new(ang / 360, 1, 1);
                    Color rgbColor = Color.HSVToRGB(newColor.x, newColor.y, newColor.z);
                    rgbColor.a = 1;

                    // 代理在圆周上的生成位置，Y取代理中心高度避免陷入地面
                    float3 spawnPos = new float3(
                        math.cos((math.PI * 2) / count * i) * radius,
                        spawnHeight,
                        math.sin((math.PI * 2) / count * i) * radius);

                    // 出生点落在障碍里就跳过：否则代理一出生就在红格中，寻路也救不回来
                    if (!GridUtility.WorldPosToNode(spawnPos, grid, gridTransform, nodes).IsAccessible)
                    {
                        continue;
                    }

                    // 面朝圆心（-spawnPos方向），用于初始朝向
                    LocalTransform locTransform = new LocalTransform()
                    {
                        Position = spawnPos,
                        Rotation = quaternion.LookRotationSafe(-spawnPos, math.up()),
                        Scale = 1
                    };

                    // 初始目标点先设置为圆心对面（后续由ConstantTargetFollower动态更新）
                    PathfindingRequester requester = new PathfindingRequester()
                    {
                        Destination = spawnPos + (locTransform.Forward() * radius * 2),
                        OperationEntity = Entity.Null,
                        RequestGiven = false,   // false = 立即触发寻路请求
                    };

                    // 设置代理的渲染颜色（通过Entities Graphics的MaterialProperty）
                    URPMaterialPropertyBaseColor color = new URPMaterialPropertyBaseColor()
                    {
                        Value = new float4(rgbColor.r, rgbColor.g, rgbColor.b, rgbColor.a)
                    };

                    // 持续追踪目标球：目标移动时自动重新寻路
                    ConstantTargetFollower targetFollower = new ConstantTargetFollower()
                    {
                        Target = sphere,
                    };

                    Entity e = ecb.Instantiate(agentPrefab);    // 克隆agentPrefab，并返回一个临时句柄作为接下来的命令参数
                    ecb.SetComponent(e, locTransform);
                    ecb.SetComponent(e, requester);
                    ecb.AddComponent(e, color);
                    ecb.AddComponent(e, targetFollower);
                }
            }

            ecb.Playback(state.EntityManager);
            ecb.Dispose();
        }
    }
}
