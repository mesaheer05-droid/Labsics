#include "include/anim1.h"
#include<iostream>
#include<cmath>
int main(){
	int choice;
	float mass,sides,radius;
	updater obj;
	std::cout<<"---Menu For Physics Simulation---"<<std::endl;
	std::cout<<"1.Create a rectangular block"<<std::endl;
	std::cout<<"2.Create a circular disk"<<std::endl;
	std::cout<<"3.Exit"<<std::endl;
	std::cout<<"Enter your choice:";
	std::cin>>choice;
	std::cout<<std::endl;
	switch(choice){
		case 1:
		 std::cout<<"Enter the mass of the block:";
		 std::cin>>mass;
		 sides=sqrt(mass);
		 obj.Draw(choice,sides);
		 break;
		case 2:
		 std::cout<<"Enter the mass of the circular block:";
		 std::cin>>mass;
		 radius=sqrt(mass/PI);
		 obj.Draw(choice,radius);
		 break;
		case 3:
		 exit(0);
	       default:
	       	std::cout<<"Invalid choice"<<std::endl;
	}
	return 0;
}
