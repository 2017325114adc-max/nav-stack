#include <atomic>
#include <iostream>
#include <thread>

std::atomic<int> counter{0};

void worker(){
	for(int i = 0; i < 100000; ++i) counter.fetch_add(1);

}

int main(){
	std::thread t1(worker);
	std::thread t2(worker);

	t1.join();
	t2.join();

	std::cout << counter.load() << '\n';

	return 0;
}
