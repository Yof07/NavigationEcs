using Unity.Burst;
using Unity.Entities;
using Unity.Transforms;
using Unity.Mathematics;
using Unity.Collections;
using Unity.Rendering;
using KNN;
using KNN.Jobs;
using Unity.Jobs;
using Unity.Physics;
using UnityEngine;

namespace Navigation
{
    /// <summary>
    /// 代理移动系统，系统的核心执行层，每帧负责：
    ///
    /// 1. 路径结果同步：
    ///    检查各代理对应的寻路操作Entity是否完成，若完成则将路径点复制到代理自身缓冲区
    ///
    /// 2. 目标追踪（ConstantTargetFollower）：
    ///    检测目标Entity位置变化，动态触发重新寻路
    ///
    /// 3. 无避障代理的移动：
    ///    简单沿路径点前进，到达路径点后切换到下一个，并通过物理射线防止穿越障碍物
    ///
    /// 4. RVO避障代理的移动（核心算法）：
    ///    a. 使用KD-Tree（KNN）查找每个代理的K近邻
    ///    b. 为每个邻居计算ORCA（最优互惠碰撞避免）速度约束线
    ///    c. 通过线性规划在所有约束下找最优速度
    ///    d. 物理射线检测阻止穿越墙壁
    /// </summary>
    [UpdateAfter(typeof(PathfindingSystem))]
    partial struct AgentMovementSystem : ISystem
    {
        // 各组件的查找缓存（在OnCreate中初始化，每帧在OnUpdate中Update）
        public ComponentLookup<PathfindingResult> AllResults;
        public BufferLookup<PathBuffer> AllPathPoints;
        public ComponentLookup<ConstantTargetFollower> AllConstantFollowers;

        public ComponentLookup<Agent> AllAgents;
        public ComponentLookup<LocalTransform> AllLocalTransforms;  // 特定组件类型的索引，用于随机访问特定类型组件
        public ComponentLookup<PathFollower> AllPathFollowers;
        public BufferLookup<NeighbourBuffer> AllAgentsNeighbours;

        // 查询在OnCreate里建一次，OnUpdate复用
        private EntityQuery PhysicsWorldSingletonQuery;
        private EntityQuery GridQuery;
        // 避障代理查询
        private EntityQuery AvoidanceAgentsQuery;

        [BurstCompile]
        public void OnCreate(ref SystemState state)
        {
            AllResults = state.GetComponentLookup<PathfindingResult>();
            AllPathPoints = state.GetBufferLookup<PathBuffer>();
            AllConstantFollowers = state.GetComponentLookup<ConstantTargetFollower>();

            AllAgents = state.GetComponentLookup<Agent>();
            AllLocalTransforms = state.GetComponentLookup<LocalTransform>();
            AllPathFollowers = state.GetComponentLookup<PathFollower>();
            AllAgentsNeighbours = state.GetBufferLookup<NeighbourBuffer>();

            PhysicsWorldSingletonQuery = new EntityQueryBuilder(Allocator.Temp)
                .WithAll<PhysicsWorldSingleton>()
                .Build(ref state);
            GridQuery = new EntityQueryBuilder(Allocator.Temp)
                .WithAll<Grid, LocalTransform, NeighbourQuerySettings, UniformGridQuerySettings>()
                .Build(ref state);
            AvoidanceAgentsQuery = new EntityQueryBuilder(Allocator.Temp)
                .WithAll<LocalTransform, AvoidanceAgent>()
                .Build(ref state);
        }

        [BurstCompile]
        public void OnUpdate(ref SystemState state)
        {
            // 每帧更新所有Lookup（确保访问最新数据）
            AllResults.Update(ref state);
            AllPathPoints.Update(ref state);
            AllConstantFollowers.Update(ref state);
            AllAgents.Update(ref state);
            AllLocalTransforms.Update(ref state);
            AllPathFollowers.Update(ref state);
            AllAgentsNeighbours.Update(ref state);

            EntityCommandBuffer ecb = new EntityCommandBuffer(Allocator.Temp);      
            NativeList<Entity> allAgents = new NativeList<Entity>(Allocator.Temp);  

            // 复用OnCreate里建的查询，避免每帧重建
            var physicsWorld = PhysicsWorldSingletonQuery.GetSingleton<PhysicsWorldSingleton>().PhysicsWorld;

            // 获取Grid参数（节点大小等）
            var grid = GridQuery.GetSingleton<Grid>();
            var gridTransform = GridQuery.GetSingleton<LocalTransform>();
            var neighbourQuerySettings = GridQuery.GetSingleton<NeighbourQuerySettings>();
            var uniformGridQuerySettings = GridQuery.GetSingleton<UniformGridQuerySettings>();

            // =============================================
            // 阶段1：路径结果同步 + 目标追踪
            // =============================================
            foreach (var (pathfindingRequester, pathFollower, agentEntity) in SystemAPI
                .Query<RefRW<PathfindingRequester>, RefRW<PathFollower>>()
                .WithAll<PathBuffer>().WithEntityAccess())
            {
                allAgents.Add(agentEntity);

                // ----- 1a. 检查寻路操作是否完成，完成则复制路径 -----
                if (pathfindingRequester.ValueRO.OperationEntity != Entity.Null &&
                    SystemAPI.Exists(pathfindingRequester.ValueRO.OperationEntity))
                {
                    PathfindingResult reqResult = AllResults[pathfindingRequester.ValueRO.OperationEntity];

                    if (reqResult.FinishedSearch)
                    {
                        if (reqResult.PathFound)
                        {
                            // 从操作Entity的路径缓冲区复制路径点到代理的路径缓冲区
                            DynamicBuffer<PathBuffer> reqPathPoints = AllPathPoints[pathfindingRequester.ValueRO.OperationEntity];
                            DynamicBuffer<PathBuffer> agentPathPoints = state.EntityManager.GetBuffer<PathBuffer>(agentEntity);

                            pathFollower.ValueRW.PathAvailable = true;
                            pathFollower.ValueRW.TargetIndex = 0;       // 从路径起点开始追踪
                            pathFollower.ValueRW.DestinationReached = false;

                            agentPathPoints.Clear();
                            for (int i = 0; i < reqPathPoints.Length; i++)
                            {
                                agentPathPoints.Add(new PathBuffer() { Point = reqPathPoints[i].Point });
                            }
                        }

                        // 路径已读取，销毁临时操作Entity（清理内存）
                        ecb.DestroyEntity(pathfindingRequester.ValueRO.OperationEntity);
                    }
                }

                // ----- 1b. 持续目标追踪：检测目标位置变化，触发重新寻路 -----
                if (AllConstantFollowers.HasComponent(agentEntity))
                {
                    ConstantTargetFollower constantTargetFollower = AllConstantFollowers[agentEntity];

                    if (constantTargetFollower.Target != Entity.Null &&
                        SystemAPI.Exists(constantTargetFollower.Target))
                    {
                        if (AllLocalTransforms.HasComponent(constantTargetFollower.Target))
                        {
                            if (constantTargetFollower.RecalculateOnStationary)
                            {
                                // 无论目标是否移动都重新寻路
                                pathfindingRequester.ValueRW.RequestGiven = false;
                                pathfindingRequester.ValueRW.Destination = AllLocalTransforms[constantTargetFollower.Target].Position;

                                constantTargetFollower.TargetLastPosition = AllLocalTransforms[constantTargetFollower.Target].Position;
                                AllConstantFollowers[agentEntity] = constantTargetFollower;
                            }
                            else
                            {
                                // 仅在目标移动超过阈值（0.01单位距离²）时重新寻路
                                if (math.distancesq(AllLocalTransforms[constantTargetFollower.Target].Position,
                                    constantTargetFollower.TargetLastPosition) > 0.01f)
                                {
                                    pathfindingRequester.ValueRW.RequestGiven = false;
                                    pathfindingRequester.ValueRW.Destination = AllLocalTransforms[constantTargetFollower.Target].Position;

                                    constantTargetFollower.TargetLastPosition = AllLocalTransforms[constantTargetFollower.Target].Position;
                                    AllConstantFollowers[agentEntity] = constantTargetFollower;
                                }
                            }
                        }
                    }
                }
            }

            // =============================================
            // 阶段2：无避障代理的移动（WithAbsent<AvoidanceAgent>）
            // =============================================
            
            // 在ecs世界中寻找所有包含Agent、PathFollower、LocalTransform、PathfindingRequester、PathBuffer且不包含AvoidanceAgent的实体
            //      WithEntityAccess暴露出对应的实体并赋给元组的最后一个字段agentEntity，agentEntity即满足所有要求的实体
            foreach (var (agent, 
                         pathFollower, 
                         agentTransform, 
                         pathRequester, 
                         agentEntity) 
                     in SystemAPI.Query<RefRW<Agent>, RefRW<PathFollower>, RefRW<LocalTransform>, RefRO<PathfindingRequester>>()
                .WithAll<PathBuffer>().WithAbsent<AvoidanceAgent>().WithEntityAccess())
            {
                if (!pathFollower.ValueRO.PathAvailable || pathFollower.ValueRO.DestinationReached) continue;

                // 强制Y轴固定在代理中心高度（防止Y轴漂移）
                PathFollowing.ClampToAgentHeight(ref agentTransform.ValueRW, agent.ValueRO);

                DynamicBuffer<PathBuffer> agentPath = state.EntityManager.GetBuffer<PathBuffer>(agentEntity);

                // 路径的目标点步进，即TargetIndex++（最后一个点用StoppingDistance阈值）
                PathFollowing.AdvanceIndex(ref pathFollower.ValueRW, agent.ValueRO, agentPath, agentTransform.ValueRO.Position, grid.NodeSize, agent.ValueRO.Radius + agent.ValueRO.StoppingDistance);

                // ----- 终点检测-----
                
                // 索引超出路径长度：到达终点
                if (pathFollower.ValueRO.TargetIndex > agentPath.Length - 1)
                {
                    pathFollower.ValueRW.DestinationReached = true;
                    continue;
                }
                // 检查是否足够接近最终目的地（精确停止）
                if (PathFollowing.IsFinalDestinationReached(pathRequester.ValueRO, agent.ValueRO, agentTransform.ValueRO.Position))
                {
                    pathFollower.ValueRW.DestinationReached = true;
                    continue;
                }

                // 计算速度，计算朝向，计算朝向当前路径点的速度用于后续位置更新
                float3 destination = PathFollowing.CurrentPoint(agentPath, agent.ValueRO, pathFollower.ValueRO.TargetIndex);
                float3 destinationDir = math.normalize(destination - agentTransform.ValueRO.Position);
                agent.ValueRW.CurrentVelocity = destinationDir * agent.ValueRO.MaxSpeed;

                // ----- 障碍物射线检测（防止穿墙）-----
                
                var collFilter = new CollisionFilter()
                {
                    BelongsTo = ~0u,
                    CollidesWith = (uint)grid.InaccessibleLMIndex, // 只检测不可通行层
                    GroupIndex = 0
                };

                bool obsAhead = false;

                // 左中右三条平行射线：只有正前方一条时，斜向贴墙仍会挤进去
                float3 rayOrigin = PathFollowing.ObstacleRayOrigin(agentTransform.ValueRO.Position, agent.ValueRO);
                float3 sideOffset = agentTransform.ValueRO.Right() * (agent.ValueRO.Radius * 0.5f);

                for (int i = -1; i <= 1; i++)
                {
                    // 射线偏移值，让射线向左偏、不偏、向右偏移
                    float3 currentOffset = sideOffset * i;

                    // 射线检测
                    obsAhead = physicsWorld.CastRay(new RaycastInput()
                    {
                        Start = rayOrigin + currentOffset,
                        End = rayOrigin + (destinationDir * agent.ValueRO.Radius) + currentOffset,
                        Filter = collFilter
                    });

                    if (obsAhead) break;
                }

                if (!obsAhead)
                {
                    // 无障碍：更新位置
                    agentTransform.ValueRW.Position += agent.ValueRW.CurrentVelocity * SystemAPI.Time.DeltaTime;

                    // 平滑旋转朝向移动方向
                    PathFollowing.ApplyRotation(ref agentTransform.ValueRW, destinationDir,
                        agent.ValueRO.TurnSpeed, SystemAPI.Time.DeltaTime);
                }
            }

            // =============================================
            // 阶段3：邻居查询（仅限有避障代理时）
            //
            // 输出产物（供阶段4消费）：每个避障代理的NeighbourBuffer
            //   - 内容：该代理的最近邻代理Entities，数量上限为NeighbourQuerySettings.MaxNeighbours
            //   - 已排除自身；已过滤"到达目的地且IgnoreAvoidanceWhenDestReached"的静止代理
            //   - 每次整体Clear后重写，不跨帧累积；邻居的位置需阶段4自行从AllLocalTransforms取（缓冲区里只存Entity，不存坐标）
            //   - 实现由NeighbourQuerySettings.Method选择：KdTree = 精确最近k个；UniformGrid = 半径内最多k个
            // =============================================
            
            // 所有避障代理的世界坐标
            NativeList<float3> avoidanceAgentsPositions = new NativeList<float3>(0, Allocator.TempJob);    // 要被Job线程用，内存活到Job线程用完

            // 如果没有任何避障代理，跳过阶段3和阶段4
            if (AvoidanceAgentsQuery.IsEmpty)
            {
                avoidanceAgentsPositions.Dispose();
                ecb.Playback(state.EntityManager);  // 把目前为止缓存的所有命令都执行
                ecb.Dispose();
                allAgents.Dispose();
                return;
            }

            // 收集所有避障代理的世界坐标
            NativeArray<Entity> avAgEnts = AvoidanceAgentsQuery.ToEntityArray(Allocator.Temp);  // 根据缓存好的查询查找符合要求的Entities
            for (int i = 0; i < avAgEnts.Length; i++)
            {
                avoidanceAgentsPositions.Add(AllLocalTransforms[avAgEnts[i]].Position);
            }

            // 使用KdTree或UniformGrid查找邻居
            if (neighbourQuerySettings.Method == NeighbourQueryMethod.KdTree)
            {
                int kNeighbours = neighbourQuerySettings.MaxNeighbours + 1; // KNN结果含自身
                WriteNeighboursWithKdTree(avoidanceAgentsPositions, kNeighbours, avAgEnts);
            }
            else
            {
                WriteNeighboursWithUniformGrid(
                    grid,
                    gridTransform,
                    uniformGridQuerySettings,
                    neighbourQuerySettings.MaxNeighbours,
                    avAgEnts,
                    avoidanceAgentsPositions);
            }

            // =============================================
            // 阶段4：RVO避障代理的移动
            // 位置和速度先记录，循环结束后统一写回
            // 避免后处理的代理通过ComponentLookup读到本帧已更新的邻居位置/速度
            // =============================================
            
            // 存储要改变的代理及其对应速度
            NativeList<Entity> newAgentEntities = new NativeList<Entity>(Allocator.Temp);
            NativeList<float3> newAgentVelocities = new NativeList<float3>(Allocator.Temp);

            foreach (var (agent,
                         pathFollower, 
                         agentAvoidance, 
                         agentTransform, 
                         pathRequester, 
                         agentEntity) in SystemAPI
                .Query<RefRW<Agent>, 
                    RefRW<PathFollower>, 
                    RefRW<AvoidanceAgent>, 
                    RefRW<LocalTransform>, 
                    RefRO<PathfindingRequester>>()
                .WithAll<PathBuffer>().WithEntityAccess())
            {
                if (!pathFollower.ValueRO.PathAvailable || pathFollower.ValueRO.DestinationReached) continue;

                // Y轴固定
                PathFollowing.ClampToAgentHeight(ref agentTransform.ValueRW, agent.ValueRO);

                DynamicBuffer<NeighbourBuffer> agentNeighbours = state.EntityManager.GetBuffer<NeighbourBuffer>(agentEntity);
                DynamicBuffer<PathBuffer> agentPath = state.EntityManager.GetBuffer<PathBuffer>(agentEntity);

                // ----- 路径点切换逻辑（最后一个点只用Radius，与阶段2不同）-----
                PathFollowing.AdvanceIndex(ref pathFollower.ValueRW, agent.ValueRO, agentPath,
                    agentTransform.ValueRO.Position, grid.NodeSize, agent.ValueRO.Radius);

                if (pathFollower.ValueRO.TargetIndex > agentPath.Length - 1)
                {
                    pathFollower.ValueRW.DestinationReached = true;
                    continue;
                }

                if (PathFollowing.IsFinalDestinationReached(pathRequester.ValueRO, agent.ValueRO, agentTransform.ValueRO.Position))
                {
                    pathFollower.ValueRW.DestinationReached = true;
                    continue;
                }

                float3 destination = PathFollowing.CurrentPoint(agentPath, agent.ValueRO, pathFollower.ValueRO.TargetIndex);

                float2 newVelocity = float2.zero;
                NativeList<OrcaLine> orcaLines = new NativeList<OrcaLine>(Allocator.Temp);

                // 理想速度方向（单位向量）：朝向当前路径点
                float2 optVel = OrcaSolver.V2(math.normalize((destination - agentTransform.ValueRO.Position)));

                // 执行ORCA速度计算（算法本体在Movement/Avoidance/OrcaSolver.cs）
                OrcaSolver.CalculateFinalVelocity(orcaLines, AllAgents, AllLocalTransforms, agent.ValueRW,
                    agentAvoidance.ValueRW, agentTransform.ValueRW,
                    destination, agentNeighbours, SystemAPI.Time.DeltaTime, optVel, ref newVelocity);

                float3 newVel3 = new float3(newVelocity.x, 0, newVelocity.y);
                float3 destinationDir = math.normalize(newVel3);

                // ----- 障碍物射线检测 -----
                var collFilter = new CollisionFilter()
                {
                    BelongsTo = ~0u,
                    CollidesWith = (uint)grid.InaccessibleLMIndex,
                    GroupIndex = 0
                };

                bool obsAhead = false;

                if (math.length(agent.ValueRO.CurrentVelocity) > 0)
                {
                    // 左中右三条平行射线（同阶段2）
                    float3 rayOrigin = PathFollowing.ObstacleRayOrigin(agentTransform.ValueRO.Position, agent.ValueRO);
                    float3 sideOffset = agentTransform.ValueRO.Right() * (agent.ValueRO.Radius * 0.5f);
                    float3 moveDir = math.normalize(agent.ValueRW.CurrentVelocity);

                    for (int i = -1; i <= 1; i++)
                    {
                        float3 currentOffset = sideOffset * i;

                        obsAhead = physicsWorld.CastRay(new RaycastInput()
                        {
                            Start = rayOrigin + currentOffset,
                            End = rayOrigin + (moveDir * agent.ValueRO.Radius) + currentOffset,
                            Filter = collFilter
                        });

                        if (obsAhead) break;
                    }
                }

                if (obsAhead)
                {
                    newVel3 = float3.zero; // 前方有障碍物，停止移动
                }
                else
                {
                    // 平滑旋转朝向移动方向
                    PathFollowing.ApplyRotation(ref agentTransform.ValueRW, destinationDir,
                        agent.ValueRO.TurnSpeed, SystemAPI.Time.DeltaTime);
                }

                // 记录本帧结果，不在循环内写回组件
                newAgentEntities.Add(agentEntity);
                newAgentVelocities.Add(newVel3);

                orcaLines.Dispose();

            }   // for each agent

            // 循环结束后统一写回位置和速度，防止在之前的循环中下一个代理读取的上一个代理已经改变的位置和速度
            for (int i = 0; i < newAgentEntities.Length; i++)
            {
                Entity agentEntity = newAgentEntities[i];
                float3 newVel3 = newAgentVelocities[i];

                LocalTransform agentTransform = AllLocalTransforms[agentEntity];
                agentTransform.Position += newVel3 * SystemAPI.Time.DeltaTime;
                AllLocalTransforms[agentEntity] = agentTransform;

                Agent agent = AllAgents[agentEntity];
                agent.CurrentVelocity = newVel3;
                AllAgents[agentEntity] = agent;
            }

            newAgentEntities.Dispose();
            newAgentVelocities.Dispose();

            // 释放所有临时内存
            avoidanceAgentsPositions.Dispose();
            avAgEnts.Dispose();

            ecb.Playback(state.EntityManager);
            ecb.Dispose();
            allAgents.Dispose();
        }
    }
}
