#include <cstdlib> // 用于 exit()
#include <fstream>
#include <iostream>
#include <regex>
#include <string>

int main()
{
    // 读取 YAML 文件内容
    std::ifstream fin("/home/duzhong/dzacs/src/dz_bt/param/params.yaml");
    std::string content((std::istreambuf_iterator<char>(fin)), std::istreambuf_iterator<char>());
    fin.close();

    // 一、修改 team_color 的值
    std::regex pattern_color("team_color: \".*?\"");
    std::string replacement_red = "team_color: \"red\"";
    std::string replacement_blue = "team_color: \"blue\"";

    std::cout << "一、你要切换己方颜色为：" << std::endl;
    std::cout << "1. red" << std::endl;
    std::cout << "2. blue" << std::endl;
    int input = 0;
    std::cin >> input;
    if (input == 1)
    {
        content = std::regex_replace(content, pattern_color, replacement_red);
    }
    else if (input == 2)
    {
        content = std::regex_replace(content, pattern_color, replacement_blue);
    }
    else
    {
        std::cout << "错误" << std::endl;
        exit(1);
    }

    // 二、修改 bt_file 的值
    std::regex pattern_tree("bt_file: \"main_\\d+\"");
    std::string replacement_tree1 = "bt_file: \"main_5\"";
    std::string replacement_tree2 = "bt_file: \"main_6\"";
    std::string replacement_tree3 = "bt_file: \"main_7\"";
    std::string replacement_tree4 = "bt_file: \"main_8\"";
    std::string replacement_tree5 = "bt_file: \"main_3\"";
    std::string replacement_tree6 = "bt_file: \"main_2\"";

    std::cout << "二、你要切换的行为树文件为：" << std::endl;
    std::cout << "1. main_5" << std::endl;
    std::cout << "2. main_6" << std::endl;
    std::cout << "3. main_7" << std::endl;
    std::cout << "4. main_8" << std::endl;
    std::cout << "5. main_3" << std::endl;
    std::cout << "6. main_2" << std::endl;
    std::cin >> input;
    if (input == 1)
    {
        content = std::regex_replace(content, pattern_tree, replacement_tree1);
    }
    else if (input == 2)
    {
        content = std::regex_replace(content, pattern_tree, replacement_tree2);
    }
    else if (input == 3)
    {
        content = std::regex_replace(content, pattern_tree, replacement_tree3);
    }
    else if (input == 4)
    {
        content = std::regex_replace(content, pattern_tree, replacement_tree4);
    }
    else if (input == 5)
    {
        content = std::regex_replace(content, pattern_tree, replacement_tree5);
    }
    else if (input == 6)
    {
        content = std::regex_replace(content, pattern_tree, replacement_tree6);
    }
    else
    {
        std::cout << "错误" << std::endl;
        exit(1);
    }

    // 写回文件
    std::ofstream fout("/home/duzhong/dzacs/src/dz_bt/param/params.yaml");
    fout << content;
    fout.close();

    std::cout << "YAML 文件修改成功，注释保留！" << std::endl;

    return 0;
}