#include <iostream>
#include <thread>
#include <mutex>

int count = 0;

std::mutex count_mutex;

void worker(){

	for(int i = 0; i < 100000; ++i){

		std::lock_guard<std::mutex> lock(count_mutex);
	       
		count++;
	}
}

int main(){

	std::thread t1(worker);
	std::thread t2(worker);

	t1.join();
	t2.join();

	std::cout << "Count: " << count << std::endl;

	return 0;
}
