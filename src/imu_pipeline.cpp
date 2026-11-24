#include "imu_types.hpp"
#include "bounded_queue.hpp"

#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>
#include <thread>
#include <functional>
#include <iomanip>

bool parseImuLine(
		const std::string& line,
		ImuSample& sample){
	std::stringstream ss(line);
	std::string fields[7];

	for(auto& field : fields) 
		if(!std::getline(ss, field, ',')) return false;

	try{
		sample.timestamp_ns = std::stoll(fields[0]);

		sample.gyro << 
			std::stod(fields[1]),
			std::stod(fields[2]),
			std::stod(fields[3]);

		sample.accel << 
			std::stod(fields[4]),
			std::stod(fields[5]),
			std::stod(fields[6]);
	} catch(...){
		return false;
	}

	return true;
}

void producer(
		const std::string& path,
		BoundedQueue<ImuSample>& queue,
		std::size_t& produced,
		std::size_t& invalid){
			std::ifstream file(path);
			std::string line;

		if(!file.is_open()){
			queue.close();
			return;
		}

		while(std::getline(file, line)){
			if(line.empty() || line[0] == '#') continue;


			ImuSample sample;

			if(!parseImuLine(line, sample)){
				++invalid;
				continue;
			}

			if(!queue.push(std::move(sample))) break;

			++produced;
		}

		queue.close();
	}


	void consumer(
			BoundedQueue<ImuSample>& queue,
			std::vector<ImuSample>& samples){
		ImuSample sample;

		while(queue.pop(sample)) samples.push_back(std::move(sample));

	}

	int main(int argc, char* argv[]){
		if(argc != 2){
			std::cerr << "Usage: imu_pipeline <csv_path>\n";
				return 1;
		}

		BoundedQueue<ImuSample> queue(256);

		std::vector<ImuSample> sample;

		std::size_t produced = 0;
		std::size_t invalid = 0;

		std::thread consumer_thread(
				consumer,
				std::ref(queue),
				std::ref(sample));

		std::thread producer_thread(
				producer,
				argv[1],
				std::ref(queue),
				std::ref(produced),
				std::ref(invalid));

		producer_thread.join();
		consumer_thread.join();

		if(produced != sample.size()){
			
			std::cerr << "Data count mismatch!\n";
			return 1;
		}

		if(sample.empty()){
			std::cerr << "No valid IMU data!\n";
			return 1;
		}

		Eigen::Vector3d gyro_mean = Eigen::Vector3d::Zero();
		Eigen::Vector3d accel_mean = Eigen::Vector3d::Zero();

		for(const auto& s : sample){
			gyro_mean += s.gyro;
			accel_mean += s.accel;
		}

		const double n = static_cast<double>(sample.size());


		gyro_mean /= n;
		accel_mean /= n;

		Eigen::Vector3d gyro_var = Eigen::Vector3d::Zero();
		Eigen::Vector3d accel_var = Eigen::Vector3d::Zero();

		for(const auto& s : sample){
			const auto gyro_diff = s.gyro - gyro_mean;
			const auto accel_diff = s.accel - accel_mean;

			gyro_var += gyro_diff.cwiseProduct(gyro_diff);
			accel_var += accel_diff.cwiseProduct(accel_diff);

		}

		gyro_var /= n;
		accel_var /= n;

		double dt_sum = 0.0;
		std::size_t dt_count = 0;

		for(std::size_t i = 1; i < sample.size(); ++i){
			const auto diff = 
				sample[i].timestamp_ns - 
				sample[i - 1].timestamp_ns;

			if(diff <= 0) continue;

			dt_sum += static_cast<double>(diff) * 1e-9;
			++dt_count;
		}

		std::cout << std::fixed << std::setprecision(6);

		std::cout << "\n========== IMU REPORT ==========\n";

		std::cout << "Produced: " << produced << '\n';

		std::cout << "Consumed: " << sample.size() << '\n';
	       
		std::cout << "Invalid:  " << invalid << '\n';
		
		std::cout << "\nGyro mean:\n"
             		  << gyro_mean.transpose() << '\n';
		
		std::cout << "\nGyro variance:\n"
              		  << gyro_var.transpose() << '\n';
		
		std::cout << "\nAccel mean:\n"
              		  << accel_mean.transpose() << '\n';
		
		std::cout << "\nAccel variance:\n"
			  << accel_var.transpose() << '\n';
		
		if(dt_count > 0){
			const double mean_dt = dt_sum / dt_count;
			
			std::cout << "\nMean dt: "
                  		  << mean_dt << " s\n";
			
			std::cout << "Frequency: "
                  		  << 1.0 / mean_dt << " Hz\n";
	       	}
		
		std::cout << "================================\n";
		
		return 0;
}
