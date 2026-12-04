//============================================================================
// Name        : test.cpp
// Author      : 
// Version     :
// Copyright   : Your copyright notice
// Description : Hello World in C++, Ansi-style
//============================================================================

#include "includes.hpp"
#include "base.hpp"
#include "image.hpp"
#include "video.hpp"
#include "rclcpp/rclcpp.hpp"

using namespace std;

void help() {
	cout << "./tsi B/I/V [nomImage][G]" << endl;
}

int main(int argc, char* argv[]) {
	cout << "!!!Hello World!!!" << endl; // prints !!!Hello World!!!
	rclcpp::init(argc, argv);

	help();

	 cout << "Hello World!"<< endl;

	if (argc < 2) {
		cout << "Not enough parameters" << endl;
		return -1;
	}

	if (!strcmp(argv[1], "B"))
					{
					Base();
					}

	else if (!strcmp(argv[1], "I"))
					{
					ImageProcess(argc, argv);
					}

		else if (!strcmp(argv[1], "V"))
					{
					DisplayVideo();
					}

		else {cout << "!!! First parameter : B/I/V !!!" << endl;}

	rclcpp::shutdown();
	return 0;
}
