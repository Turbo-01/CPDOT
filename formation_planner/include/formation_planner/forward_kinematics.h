// Created by weijian on 14/06/24.
#pragma once
#include <Eigen/Dense>
#include <vector>

#ifndef SRC_FORWARD_KINEMATICS_H
#define SRC_FORWARD_KINEMATICS_H

namespace forward_kinematics {
struct Point {
    double x, y;
};

// VVCM_FK.m-对应-ForwardKinematics::SolveFk	整体正向运动学求解器，穷举组合，调用求解器
class ForwardKinematics {
public:
    explicit ForwardKinematics(int num_robot, double height, std::vector<std::vector<double>> vertice_initial_set, std::vector<std::vector<double>> robot_pos_set);
    bool SolveFk(
// MATLAB 中用于枚举所有可能的拉紧索组合，逐一调用 VVCM_CQP 并判断是否可行：
        std::vector<std::vector<double>> vertice_initial_set,
        std::vector<std::vector<double>> robot_pos_set,
        std::vector<std::vector<double>>& pos_3d, 
        std::vector<std::vector<double>>& pos_2d, std::vector<std::vector<int>>& taut_set,
        const double zr
        );

private:
// FormationFeasible.m	FormationFeasible	机器人布阵合法性判断
    bool FormationFeasible(const std::vector<std::vector<double>>& initial_sets_2d, const std::vector<std::vector<double>>& robot_pos_set);
    void generateCombinations(const int N, const int k, const int start, std::vector<int>& current, std::vector<std::vector<int>>& result);    
    std::vector<std::vector<int>> NChooseK(const int num_robot, const int num_taut);\
// 构建A1 A2矩阵
    void createMatrices(const std::vector<Eigen::Vector4d>& aij, const std::vector<double>& bij,           
        int k,                                   
        Eigen::MatrixXd& A1,                      
        Eigen::VectorXd& b1,                      
        Eigen::MatrixXd& A2,       
        Eigen::VectorXd& b2                    
    );
    bool CheckRankEquality(const Eigen::MatrixXd& A1, const Eigen::VectorXd& b1);
// 提取最大秩子系统
    void findFullRowRankMatrix(
        const Eigen::MatrixXd& A1, 
        const Eigen::VectorXd& b1, 
        Eigen::MatrixXd& A11, 
        Eigen::VectorXd& b11);

// VVCM_CQP.m	solveXAndLambda + CheckFeasibility + CheckForceClosure	针对一组拉紧绳索求解 CQP 问题
//  解拉格朗日系统
    void solveXAndLambda(
        const Eigen::Vector4d& c,       
        const Eigen::MatrixXd& A11,      
        const Eigen::VectorXd& b11,      
        Eigen::Vector4d& x,              
        Eigen::VectorXd& lambda          
    );
// 检查 slack 约束 + 计算 zo
    bool CheckFeasibility(    
    const Eigen::Vector4d& x,        
    const Eigen::MatrixXd& A2,       
    const Eigen::VectorXd& b2,     
    double xi1, double yi1,          
    double xvi1, double yvi1,        
    double zr,                       
    double& zo                      
    );
// 判断投影点在 taut polygon 内
    bool CheckForceClosure(const Eigen::Vector4d& x, const std::vector<Eigen::Vector2d>& polygon);
    bool isPointInPolygon(const std::vector<Point>& polygon, const Point& point); 
    int num_robot_; 
    double height_;
    std::vector<std::vector<double>> vertice_initial_set_; 
    std::vector<std::vector<double>> robot_pos_set_;
};

}

#endif // SRC_FORWARD_KINEMATICS_H