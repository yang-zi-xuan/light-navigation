#ifndef FIESTA_HPP
#define FIESTA_HPP

#include <vector>
#include <limits>
#include <cmath>
#include <queue>
#include <utility>
#include <iostream>

#include <Eigen/Eigen>
#include <tbb/concurrent_vector.h>
#include <tbb/parallel_for.h>
#include <tbb/blocked_range.h>

struct QueueElement
{
    Eigen::Vector2i point_;
    double distance_;
    int idx_;
    bool operator<(const QueueElement &h) const
    {
        return distance_ > h.distance_;
    }
};

class FIESTA
{

  private:
    static constexpr double infinity_ = std::numeric_limits<double>::infinity();
    static constexpr int undefined_ = -1e5;

  public:
    FIESTA() = default;

    FIESTA(const Eigen::Vector2i &size, const double &cellScale)
        : mapSize(size), scale(cellScale), cellNum(size.prod()), esdf(cellNum + 1, undefined_),
          obstacles(cellNum, false), status_cnt(cellNum, 0),
          closest_obstacle_(cellNum + 1, Eigen::Vector2i(undefined_, undefined_)),
          head_(cellNum + 1, undefined_), prev_(cellNum + 1, undefined_),
          next_(cellNum + 1, undefined_)
    {
        reserved_idx_4_undefined_ = cellNum;
        update_bottom_.reserve(cellNum / 10);
        // 用预分配的容器构造 priority_queue
        update_queue_ =
            std::priority_queue<QueueElement, std::vector<QueueElement>,
                                std::less<QueueElement>>(std::less<QueueElement>(), // 比较器
                                                         std::move(update_bottom_) // 移动底层容器
            );
        insert_queue_.reserve(cellNum / 10);
        delete_queue_.reserve(cellNum / 10);
    }

    Eigen::Vector2i mapSize;        /**< 地图尺寸，以网格数计 */
    double scale;                   /**< 每个格子的实际尺寸 */
    int cellNum;                    /**< 总格子数 */
    std::vector<double> esdf;       /**< 每个格子的 ESDF 值 */
    std::vector<uint8_t> obstacles; /**< 障碍物信息, true 表示存在障碍 */
    std::vector<uint8_t> status_cnt;
    std::vector<Eigen::Vector2i> closest_obstacle_;

  private:
    std::vector<int> head_, prev_, next_;
    std::vector<QueueElement> insert_queue_;
    std::vector<QueueElement> delete_queue_;
    std::vector<QueueElement> update_bottom_;
    std::priority_queue<QueueElement, std::vector<QueueElement>, std::less<QueueElement>>
        update_queue_;

    int num_dirs_ = 4;
    Eigen::Vector2i dirs_[8] = {{1, 0}, {-1, 0}, {0, 1},  {0, -1},
                                {1, 1}, {1, -1}, {-1, 1}, {-1, -1}};

    int reserved_idx_4_undefined_;

  public:
    inline int insertCount() const
    {
        return insert_queue_.size();
    }
    inline int deleteCount() const
    {
        return delete_queue_.size();
    }
    inline void fixESDF(std::vector<Eigen::Vector2i> &new_closest_obstacles)
    {
        tbb::concurrent_vector<std::pair<int, int>> insert_pairs;
        tbb::concurrent_vector<std::pair<int, int>> delete_pairs;

        tbb::parallel_for(tbb::blocked_range<int>(0, cellNum),
                          [&](const tbb::blocked_range<int> &r)
                          {
                              for (int id_ = r.begin(); id_ < r.end(); ++id_)
                              {
                                  if (new_closest_obstacles[id_] != closest_obstacle_[id_])
                                  {
                                      insert_pairs.push_back(
                                          std::make_pair(Vox2Idx(new_closest_obstacles[id_]), id_));
                                      delete_pairs.push_back(
                                          std::make_pair(Vox2Idx(closest_obstacle_[id_]), id_));
                                      closest_obstacle_[id_] = new_closest_obstacles[id_];
                                  }
                              }
                          });
        for (const auto &pair_ : delete_pairs)
        {
            DeleteFromList(pair_.first, pair_.second);
        }

        for (const auto &pair_ : insert_pairs)
        {
            InsertIntoList(pair_.first, pair_.second);
        }
        insert_queue_.clear();
        delete_queue_.clear();
    }

    /**
     * @brief 根据离散网格索引将障碍物置为 true，同时 SDF 值置为 0
     */
    inline void setObstacle(const Eigen::Vector2i &id, const bool cell_status)
    {
        if (isInMap(id))
        {
            int idx = Vox2Idx(id);

            if (esdf[idx] < 0)
            {
                esdf[idx] = infinity_;
                status_cnt[idx] = 1;
                InsertIntoList(reserved_idx_4_undefined_, idx);
                if (cell_status)
                {
                    insert_queue_.push_back(QueueElement{id, 0.0, idx});
                    obstacles[idx] = cell_status;
                }
                return;
            }
            if (cell_status == obstacles[idx])
            {
                ++status_cnt[idx];
            }
            else
            {
                --status_cnt[idx];
                if (!status_cnt[idx])
                {
                    if (cell_status)
                    {
                        insert_queue_.push_back(QueueElement{id, 0.0, idx});
                        obstacles[idx] = cell_status;
                    }
                    else
                    {
                        delete_queue_.push_back(QueueElement{id, infinity_, idx});
                        obstacles[idx] = cell_status;
                    }
                    status_cnt[idx] = 1;
                }
            }
        }
    }
    inline void setObstacleF(const Eigen::Vector2i &id, const bool cell_status)
    {
        if (isInMap(id))
        {
            int idx = Vox2Idx(id);

            if (esdf[idx] < 0)
            {
                esdf[idx] = infinity_;
                status_cnt[idx] = 1;
                InsertIntoList(reserved_idx_4_undefined_, idx);
                if (cell_status)
                {
                    insert_queue_.push_back(QueueElement{id, 0.0, idx});
                    obstacles[idx] = cell_status;
                }
                return;
            }
            status_cnt[idx] = 1;
            if (cell_status != obstacles[idx])
            {
                if (cell_status)
                {
                    insert_queue_.push_back(QueueElement{id, 0.0, idx});
                    obstacles[idx] = cell_status;
                }
                else
                {
                    delete_queue_.push_back(QueueElement{id, infinity_, idx});
                    obstacles[idx] = cell_status;
                }
            }
        }
    }
    inline void resetQueueMemory(size_t small_reserve_size)
    {
        // 完全释放内存
        insert_queue_ = std::vector<QueueElement>();
        delete_queue_ = std::vector<QueueElement>();

        // 重新预分配小容量
        insert_queue_.reserve(small_reserve_size);
        delete_queue_.reserve(small_reserve_size);

        // 可选：同时重置 update_queue_
        update_queue_ =
            std::priority_queue<QueueElement, std::vector<QueueElement>, std::less<QueueElement>>();
    }

    inline bool isInMap(const Eigen::Vector2i &point) const
    {
        return point.x() >= 0 && point.y() >= 0 && point.x() < mapSize(0) && point.y() < mapSize(1);
    }

    inline double Dist(const Eigen::Vector2i &p1, const Eigen::Vector2i &p2) const
    {
        int dx = p1.x() - p2.x();
        int dy = p1.y() - p2.y();
        return std::sqrt(static_cast<double>(dx * dx + dy * dy)) * scale;
    }

    inline void DeleteFromList(int link, int idx)
    {
        if (prev_[idx] != undefined_)
            next_[prev_[idx]] = next_[idx];
        else
            head_[link] = next_[idx];
        if (next_[idx] != undefined_)
            prev_[next_[idx]] = prev_[idx];
        prev_[idx] = next_[idx] = undefined_;
    }

    inline void InsertIntoList(int link, int idx)
    {
        if (head_[link] == undefined_)
            head_[link] = idx;
        else
        {
            prev_[head_[link]] = idx;
            next_[idx] = head_[link];
            head_[link] = idx;
        }
    }

    inline int Vox2Idx(const Eigen::Vector2i &point)
    {
        if (point(0) == undefined_)
            return reserved_idx_4_undefined_;
        return point.x() + point.y() * mapSize(0);
    }
    inline void updateESDF()
    {
        if (insert_queue_.empty() && delete_queue_.empty())
            return;
        QueueElement xx;
        for (const auto &xx : insert_queue_)
        {
            int idx = xx.idx_;
            if (obstacles[idx])
            {
                // Exist after a whole brunch of updates
                // delete previous link & create a new linked-list
                DeleteFromList(Vox2Idx(closest_obstacle_[idx]), idx);
                closest_obstacle_[idx] = xx.point_;
                esdf[idx] = 0.0;
                InsertIntoList(idx, idx);
                update_queue_.push(xx);
            }
        }

        for (const auto &xx : delete_queue_)
        {
            int idx = xx.idx_;
            if (!obstacles[idx])
            {
                // doesn't Exist after a whole brunch of updates

                int next_obs_idx;
                for (int obs_idx = head_[idx]; obs_idx != undefined_; obs_idx = next_obs_idx)
                {

                    closest_obstacle_[obs_idx] = Eigen::Vector2i(undefined_, undefined_);
                    Eigen::Vector2i obs_vox =
                        Eigen::Vector2i(obs_idx % mapSize(0), obs_idx / mapSize(0));

                    double distance = infinity_;
                    // find neighborhood whose closest obstacles Exist
                    for (const auto &dir : dirs_)
                    {
                        Eigen::Vector2i new_pos = obs_vox + dir;
                        int new_pos_idx = Vox2Idx(new_pos);
                        if (isInMap(new_pos) && closest_obstacle_[new_pos_idx](0) != undefined_ &&
                            obstacles[Vox2Idx(closest_obstacle_[new_pos_idx])])
                        {
                            // if in range and closest obstacles Exist
                            double tmp = Dist(obs_vox, closest_obstacle_[new_pos_idx]);
                            if (tmp < distance)
                            {
                                distance = tmp;
                                closest_obstacle_[obs_idx] = closest_obstacle_[new_pos_idx];
                            }
                            break;
                        } // if
                    } // for neighborhood

                    // destroy the linked-list
                    prev_[obs_idx] = undefined_;
                    next_obs_idx = next_[obs_idx];
                    next_[obs_idx] = undefined_;

                    esdf[obs_idx] = distance;
                    if (distance < infinity_)
                    {
                        update_queue_.push(QueueElement{obs_vox, distance, obs_idx});
                    }
                    int new_obs_idx = Vox2Idx(closest_obstacle_[obs_idx]);
                    InsertIntoList(new_obs_idx, obs_idx);
                } // for obs_idx
                head_[idx] = undefined_;
            } // if
        } // delete_queue_
        // int times = 0, change_num = 0;
        // int cnt = 0;
        // int valid_pops = 0;
        while (!update_queue_.empty())
        {
            QueueElement xx = update_queue_.top();
            // cnt++;
            update_queue_.pop();
            int idx = xx.idx_;
            if (xx.distance_ != esdf[idx])
                continue;
            // times++;
            bool change = false;
            for (int i = 0; i < num_dirs_; i++)
            {
                Eigen::Vector2i new_pos = xx.point_ + dirs_[i];
                if (isInMap(new_pos))
                {
                    int new_pos_idx = Vox2Idx(new_pos);
                    if (closest_obstacle_[new_pos_idx](0) == undefined_)
                        continue;
                    double tmp = Dist(xx.point_, closest_obstacle_[new_pos_idx]);

                    if (esdf[idx] > tmp)
                    {
                        esdf[idx] = tmp;
                        change = true;
                        DeleteFromList(Vox2Idx(closest_obstacle_[idx]), idx);

                        int new_obs_idx = Vox2Idx(closest_obstacle_[new_pos_idx]);
                        InsertIntoList(new_obs_idx, idx);
                        closest_obstacle_[idx] = closest_obstacle_[new_pos_idx];
                    }
                }
            }

            if (change)
            {
                // change_num++;
                update_queue_.push(QueueElement{xx.point_, esdf[idx], idx});
                continue;
            }
            // valid_pops++;
            int new_obs_idx = Vox2Idx(closest_obstacle_[idx]);
            for (const auto &dir : dirs_)
            {
                Eigen::Vector2i new_pos = xx.point_ + dir;
                if (isInMap(new_pos))
                {
                    int new_pos_id = Vox2Idx(new_pos);

                    double tmp = Dist(new_pos, closest_obstacle_[idx]);

                    if (esdf[new_pos_id] > tmp)
                    {
                        esdf[new_pos_id] = tmp;
                        DeleteFromList(Vox2Idx(closest_obstacle_[new_pos_id]), new_pos_id);

                        InsertIntoList(new_obs_idx, new_pos_id);
                        closest_obstacle_[new_pos_id] = closest_obstacle_[idx];
                        update_queue_.push(QueueElement{new_pos, tmp, new_pos_id});
                    }
                }
            }
        }
        // std::cout << "Update time: " << cnt << " " << (100.0 * valid_pops / cnt) << "%" << std::endl;
        // std::cout << "Insert queue size: " << insert_queue_.size()
        //           << ", capacity: " << insert_queue_.capacity() << std::endl;
        // std::cout << "Delete queue size: " << delete_queue_.size()
        //           << ", capacity: " << delete_queue_.capacity() << std::endl;
        // // total_time_ += times;
        // std::cout << "Expanding " << times << " nodes, with change_num = " << change_num << ", accumulator = " << total_time_
        //      << std::endl;
        insert_queue_.clear();
        delete_queue_.clear();
    }
};

#endif