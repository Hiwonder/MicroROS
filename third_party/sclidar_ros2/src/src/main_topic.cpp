#include <stdio.h>
#include <stdlib.h>
#include "node_lidar.h"

int main(int argc, char **argv)
{
	fflush(stdout);
	node_lidar.lidar_general_info.version = 1;
	node_start_topic(argc, argv);
}
