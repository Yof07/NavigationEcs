using Unity.Burst;
using Unity.Entities;
using Unity.Transforms;
using Unity.Collections;
using UnityEngine;

namespace Navigation
{
    /// <summary>
    /// 寻路请求调度系统，负责收集代理的寻路请求并以受控频率提交给PathfindingSystem
    ///
    /// 工作流程：
    /// 1. 检查是否有新的寻路请求（PathfindingRequester.RequestGiven == false）
    /// 2. 若配置了DontPath策略，检查起点和终点是否在同一岛屿，不同则跳过
    /// 3. 将合法请求加入全局寻路请求队列（PathfindingRequestQueueElement）
    /// 4. 每帧从队列头部取出最多MaxPathfindingOpsPerFrame个操作，
    ///    创建对应的寻路操作Entity（含PathfindingOperation + PathfindingResult + PathBuffer）
    ///
    /// 系统顺序：在PathfindingSystem之前执行（队列生产者）
    /// </summary>
    [UpdateAfter(typeof(CheckNodeIslandSystem))]
    partial struct PathfindingRequestSystem : ISystem
    {
        // 组件查找缓存
        ComponentLookup<PathfindingRequester> AllRequesters;
        ComponentLookup<LocalTransform> AllLocalTransforms;
        ComponentLookup<PathfindingResult> AllPathfindingResults;

        [BurstCompile]
        public void OnCreate(ref SystemState state)
        {
            AllRequesters = state.GetComponentLookup<PathfindingRequester>();
            AllPathfindingResults = state.GetComponentLookup<PathfindingResult>(true); // 只读
            AllLocalTransforms = state.GetComponentLookup<LocalTransform>(true);         // 只读
        }

        [BurstCompile]
        public void OnUpdate(ref SystemState state)
        {
            AllRequesters.Update(ref state);
            AllLocalTransforms.Update(ref state);
            AllPathfindingResults.Update(ref state);

            EntityCommandBuffer ecb = new EntityCommandBuffer(Allocator.Temp);

            // 获取全局单例：寻路请求队列、节点岛屿ID、节点数组
            DynamicBuffer<PathfindingRequestQueueElement> requestQueue = SystemAPI.GetSingletonBuffer<PathfindingRequestQueueElement>();
            DynamicBuffer<NodeIslandBuffer> nodeIslandIDs = SystemAPI.GetSingletonBuffer<NodeIslandBuffer>();
            DynamicBuffer<GridNodesBuffer> nodes = SystemAPI.GetSingletonBuffer<GridNodesBuffer>();

            PathfindingParameters pathfindingParameters = new PathfindingParameters();

            // 遍历所有同时拥有Grid + LocalTransform + PathfindingParameters三个组件的网格entity
            // （不要求"仅拥有"这三个组件；工程中通常只有一个网格entity，本循环实际只执行一次）
            // 每轮迭代解构出的是"当前匹配entity"身上这三个组件的只读引用包装（RefRO），
            // 用 .ValueRO读值，如需写回则要用RefRW + .ValueRW
            foreach (var (grid, gridLocalTransform, pathfindingParams) in SystemAPI
                         .Query<RefRO<Grid>, RefRO<LocalTransform>, RefRO<PathfindingParameters>>())
            {
                pathfindingParameters = pathfindingParams.ValueRO;

                int d = grid.ValueRO.NodeXCount > grid.ValueRO.NodeYCount ? grid.ValueRO.NodeXCount : grid.ValueRO.NodeYCount;

                // DontPath策略需要岛屿数据已就绪，否则等待
                if (grid.ValueRO.DifferentIslandsPolicy == DifferentIslandsPolicy.DontPath)
                {
                    // 如果不是每个节点的岛屿id都明确，即岛屿数据还被准备好，则退出
                    /*
                     * 因为岛屿系统的节点数据是在第二帧才有的，所以有可能第一帧执行这个函数的时候数据还没准备好，
                     * 因而要检测，否则nodeIslandIDs这个数组为空，后续读数组下标会越界
                     */
                    // 上面说的是"第一帧数据还没就绪"的正常情形；除此之外，
                    // 岛屿id数与节点数必须一一对应 —— 长度对不上就是数据坏了，再拿它做下标读
                    // 会越界或读到过期数据所以下面这条判断改成有声：条件用 !=（多出来同样是坏），
                    // 命中就报错再return，不静默放过
                    if (nodeIslandIDs.Length != nodes.Length)
                    {
                        Debug.LogError($"[PathfindingRequestSystem] 岛屿数据长度 {nodeIslandIDs.Length} 与节点数 {nodes.Length} 不一致，本帧跳过请求处理");
                        return;
                    }
                }

                // 遍历所有有寻路请求的代理，如果它们的起点和终点在不同岛屿就跳过，
                //      如果请求队列中没有这个代理就加入请求队列
                foreach (var (requester, localTransform, entity) in SystemAPI
                             .Query<RefRW<PathfindingRequester>, RefRO<LocalTransform>>().WithEntityAccess())
                {
                    
                    if (!requester.ValueRO.RequestGiven) // RequestGiven == false表示有新请求
                    {
                        // ===== 岛屿连通性检查（DontPath策略）=====
                        if (grid.ValueRO.DifferentIslandsPolicy == DifferentIslandsPolicy.DontPath)
                        {
                            // 将代理当前位置和目标位置转换为网格节点
                            GridNode startNode = GridUtility.WorldPosToNode(localTransform.ValueRO.Position, grid.ValueRO,
                                gridLocalTransform.ValueRO, nodes);

                            GridNode targetNode = GridUtility.WorldPosToNode(requester.ValueRO.Destination, grid.ValueRO,
                                gridLocalTransform.ValueRO, nodes);

                            // 计算起始节点和目标节点在数组中的一维索引来在后续nodeIslandIDs中查找对应的岛屿id
                            int startIndex = 0;
                            if (grid.ValueRO.NodeXCount > grid.ValueRO.NodeYCount)
                                startIndex = startNode.X + startNode.Y * d;
                            else startIndex = startNode.Y + startNode.X * d;

                            int targetIndex = 0;
                            if (grid.ValueRO.NodeXCount > grid.ValueRO.NodeYCount)
                                targetIndex = targetNode.X + targetNode.Y * d;
                            else targetIndex = targetNode.Y + targetNode.X * d;

                            // 如果起点和终点的岛屿ID不同，跳过此次寻路请求
                            if (nodeIslandIDs[startIndex].IslandID != nodeIslandIDs[targetIndex].IslandID)
                            {
                                requester.ValueRW.RequestGiven = true; // 标记为已处理（防止反复检测）
                                continue;
                            }
                        }
 
                        // ===== 寻路请求队列去重和更新 =====
                        bool entityHasRequest = false;

                        // 检查队列中是否早已有此代理的请求，避免重复添加
                        for (int i = 0; i < requestQueue.Length; i++)
                        {
                            if (requestQueue[i].RequestingAgentEntity == entity)
                            {
                                entityHasRequest = true;
                                break;
                            }
                        }
                        // 队列中没有此代理的请求，新增
                        if (!entityHasRequest)
                        {
                            requestQueue.Add(new PathfindingRequestQueueElement()
                            {
                                RequestingAgentEntity = entity
                            });
                        }

                        requester.ValueRW.RequestGiven = true; // 标记请求已提交到队列
                    }
                }
            }

            // ===== 时间分片：每帧最多取出MaxPathfindingOpsPerFrame个操作执行 =====
            
            int count = 0;

            // 给请求代理队列的前count个代理更新或创建寻路操作
            while (count < pathfindingParameters.MaxPathfindingOpsPerFrame && requestQueue.Length > 0)
            {
                // 获取请求队列头部的代理的请求组件
                PathfindingRequester requester = AllRequesters[requestQueue[0].RequestingAgentEntity];

                if (SystemAPI.Exists(requester.OperationEntity))    // 查看请求组件的寻路操作对应Entity是否存在，
                                                                    // Exist用当前Entity和EntityManager中的Entity进行版本比对，也会检查EntityManager中的version是否奇数来判断Entity是否有效
                {
                    // 操作Entity已存在：检查寻路是否已经结束，若是则更新这个寻路操作的相关组件（代理位置可能已变化）
                    
                    PathfindingResult result = AllPathfindingResults[requester.OperationEntity];    // 获取result判断寻路状况，result是随着操作Entity一起创建的
                    if (!result.FinishedSearch)
                    {
                        // 尚未完成，更新起点坐标（使用当前实时位置）
                        ecb.SetComponent(requester.OperationEntity, new PathfindingResult());
                        ecb.SetComponent(requester.OperationEntity, new PathfindingOperation()
                        {
                            StartPoint = AllLocalTransforms[requestQueue[0].RequestingAgentEntity].Position,
                            TargetPoint = requester.Destination
                        });
                    }
                }
                else
                {
                    // 操作Entity不存在(游戏开始运行、帧末操作Entity被销毁等)：创建新操作Entity并添加寻路所需组件
                    Entity e = state.EntityManager.CreateEntity();
                    requester.OperationEntity = e; // 记录操作Entity引用到代理

                    ecb.AddComponent<PathfindingResult>(e);  // 结果标志（初始false/false）
                    ecb.AddComponent<PathfindingOperation>(e, new PathfindingOperation()
                    {
                        StartPoint = AllLocalTransforms[requestQueue[0].RequestingAgentEntity].Position,
                        TargetPoint = requester.Destination
                    });
                    ecb.AddBuffer<PathBuffer>(e);   // 路径点缓冲区
                }
                // 将更新OperationEntity后的requester写回
                AllRequesters[requestQueue[0].RequestingAgentEntity] = requester;

                requestQueue.RemoveAt(0); // 从队列移除已处理的请求
                
                count++;
            }

            ecb.Playback(state.EntityManager);  // 根据命令记录顺序逐条执行命令
            ecb.Dispose();
        }
    }
}
