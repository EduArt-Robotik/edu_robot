#include "edu_robot/hardware/communicator.hpp"

#include <edu_robot/state.hpp>
#include <edu_robot/hardware_error.hpp>
#include <edu_robot/component_error.hpp>

#include <rclcpp/logging.hpp>

#include <chrono>
#include <cstddef>
#include <exception>
#include <future>
#include <mutex>
#include <sys/socket.h>
#include <thread>
#include <utility>
#include <sys/ioctl.h>
#include <arpa/inet.h>
#include <unistd.h>

namespace eduart {
namespace robot {
namespace hardware {

using namespace std::chrono_literals;

Communicator::Communicator(
  std::shared_ptr<CommunicationDevice> device, const std::chrono::milliseconds wait_time_sending)
  : _device(device)
  , _is_running(true)
  , _new_incoming_requests(false)
  , _wait_time_after_sending(wait_time_sending)
  , _new_received_data(false)
{
  _tcp_sending_thread = std::thread([this]{
    processSending(_wait_time_after_sending);
  });
  _tcp_receiving_thread = std::thread([this]{
    processReceiving();
  });
  _handling_thread = std::thread([this]{
    processing();
  });
}

Communicator::~Communicator()
{
  RCLCPP_INFO(rclcpp::get_logger("Communicator"), "shuting down...");

  _is_running = false;
  _handling_thread.join();
  _tcp_sending_thread.join();
  _tcp_receiving_thread.join();  
}

std::future<Request> Communicator::sendRequest(Request request, const std::chrono::milliseconds timeout)
{
  std::promise<Request> feedback;
  auto future = feedback.get_future();
  {
    std::lock_guard lock(_mutex_data_input);
    _incoming_requests.emplace(PendingRequest{
      std::move(request), std::move(feedback), std::chrono::steady_clock::now() + timeout});
    _new_incoming_requests = true;
  }

  return future;
}

void Communicator::registerRxDataEndpoint(std::shared_ptr<RxDataEndPoint> endpoint)
{
  std::lock_guard guard(_mutex_rx_data_endpoint);
  _rx_data_endpoint.push_back(endpoint);
}

message::RxMessageDataBuffer Communicator::getRxBuffer()
{
  // Make received data available for polling.
  std::lock_guard guard(_mutex_received_data_copy);
  return _rx_buffer_copy;
}

template <typename Left, typename Right>
static bool is_same(const Left& lhs, const Right& rhs) {
  if (lhs.empty()) {
    // if search pattern is empty than accept message
    return true;
  }
  if (lhs.size() > rhs.size()) {
    return false;
  }

  bool is_same = true;
  
  for (std::size_t i = 0; i < lhs.size(); ++i) {
    is_same &= lhs[i] == rhs[i];
  }

  return is_same;
}

void Communicator::processing()
{
  while (_is_running) {
    auto start = std::chrono::system_clock::now();
    const auto now = std::chrono::steady_clock::now();

    const auto set_timeout = [](std::promise<Request>& feedback) {
      feedback.set_exception(std::make_exception_ptr(
        HardwareError(State::SHIELD_REQUEST_TIMEOUT, "Request Timeout!.")));
    };

    // Remove expired requests before they can be sent or matched to a response.
    {
      std::lock_guard lock(_mutex_data_input);
      std::queue<PendingRequest> pending;
      while (!_incoming_requests.empty()) {
        auto request = std::move(_incoming_requests.front());
        _incoming_requests.pop();
        if (request.deadline <= now) {
          set_timeout(request.feedback);
        } else {
          pending.emplace(std::move(request));
        }
      }
      _incoming_requests.swap(pending);
      _new_incoming_requests = !_incoming_requests.empty();
    }

    {
      std::queue<std::pair<PendingRequest, std::future<void>>> pending;
      while (!_is_being_send.empty()) {
        auto request = std::move(_is_being_send.front());
        _is_being_send.pop();
        if (request.first.deadline <= now) {
          set_timeout(request.first.feedback);
        } else {
          pending.emplace(std::move(request));
        }
      }
      _is_being_send.swap(pending);
    }

    {
      for (auto it = _open_request.begin(); it != _open_request.end();) {
        if (it->deadline <= now) {
          set_timeout(it->feedback);
          it = _open_request.erase(it);
        } else {
          ++it;
        }
      }
    }

    {
      std::lock_guard lock(_mutex_sending_data);
      std::queue<ScheduledSending> pending;
      while (!_sending_in_progress.empty()) {
        auto sending = std::move(_sending_in_progress.front());
        _sending_in_progress.pop();
        if (sending.deadline > now) {
          pending.emplace(std::move(sending));
        }
      }
      _sending_in_progress.swap(pending);
    }

    // Process New Input Requests
    if (_new_incoming_requests) {
      // Get next tx message that should be sent.
      std::scoped_lock lock(_mutex_sending_data, _mutex_data_input);
      auto request = std::move(_incoming_requests.front());
      _incoming_requests.pop();
      // Add tx message to sending queue. The data pointer must not be changed as long the data will be sent. 
      auto tx_buffer = request.request._request_message;
      const auto deadline = request.deadline;
      TaskSendingUart task([this, tx_buffer = std::move(tx_buffer), deadline]{
        if (std::chrono::steady_clock::now() >= deadline) {
          throw HardwareError(State::SHIELD_REQUEST_TIMEOUT, "Request Timeout!.");
        }
        _device->send(tx_buffer.data(), tx_buffer.size());
      });
      auto future = task.get_future();
      _sending_in_progress.emplace(ScheduledSending{std::move(task), deadline});
      _is_being_send.emplace(std::move(request), std::move(future));
      _new_incoming_requests = _incoming_requests.size() > 0;
    }

    // Process Being Sent Messages
    if (!_is_being_send.empty() && _is_being_send.front().second.wait_for(0ms) == std::future_status::ready) {
      // Sending is complete.
      auto request = std::move(_is_being_send.front().first);
      auto future = std::move(_is_being_send.front().second);
      _is_being_send.pop();

      try {
        if (request.deadline <= std::chrono::steady_clock::now()) {
          throw HardwareError(State::SHIELD_REQUEST_TIMEOUT, "Request Timeout!.");
        }
        // If get doesn't throw an exception --> sending was ok.
        future.get();
        // Request was successfully sent to the shield.
        request.request._state = Request::State::SENT;

        if (request.request._response_search_pattern.empty()) {
          // no response search pattern available --> request is finished
          request.feedback.set_value(std::move(request.request));
        }
        else {
          // response search pattern available --> move request to open requests
          _open_request.emplace_back(std::move(request));
        }
      }
      catch (...) {
        // Forward exception to original requester.
        if (request.deadline <= std::chrono::steady_clock::now()) {
          set_timeout(request.feedback);
        } else {
          request.feedback.set_exception(std::current_exception());
        }
      }
    }

    // Handle Received Tcp Data
    // if (_new_received_data == true && _open_request.empty() == false) {
    if (_new_received_data == true) {      
      // Reading data thread is waiting.
      try {
        message::RxMessageDataBuffer rx_buffer;
        {
          std::unique_lock lock(_mutex_receiving_data);
          rx_buffer = std::move(_rx_buffer_queue.front());
          _rx_buffer_queue.pop();

          if (_rx_buffer_queue.size() == 0) {
            _new_received_data = false;
          }
        }        
        {
          // Make received data available for polling.
          std::lock_guard guard(_mutex_received_data_copy);
          _rx_buffer_copy = rx_buffer;
        }

        // Check if received data matches to an end point and call it if it does.
        {
          std::lock_guard guard(_mutex_rx_data_endpoint);

          for (auto& endpoint : _rx_data_endpoint) {
            if (is_same(endpoint->searchPattern(), rx_buffer)) {
              endpoint->call(rx_buffer);
            }
          }
        }

        // Check if received data matches to an open request.
        for (auto it =_open_request.begin(); it != _open_request.end();) {
          if (it->deadline <= std::chrono::steady_clock::now()) {
            set_timeout(it->feedback);
            it = _open_request.erase(it);
            continue;
          }

          const auto& search_pattern = it->request._response_search_pattern;

          if (is_same(search_pattern, rx_buffer)) {
            // Found Corresponding Request
            auto request = std::move(*it);
            it = _open_request.erase(it);

            // Add received message to request, update state and send it back to sender using promise.
            request.request._state = Request::State::RECEIVED;
            request.request._response_message = std::move(rx_buffer);
            request.feedback.set_value(std::move(request.request));
            break;
          }
          // else
          ++it;
        }
      }
      catch (std::exception& ex) {
        RCLCPP_ERROR_STREAM(
          rclcpp::get_logger("Communicator"),
          "Error occurred during reading TCP interface: what() = " << ex.what()
        );
      }
    }

    // Make a period of 1ms if nothing to do.
    if (_rx_buffer_queue.empty()) {
      if (std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::system_clock::now() - start) < 1ms) {
        const auto diff = 1ms - std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::system_clock::now() - start);
        std::this_thread::sleep_for(diff);      
      }
    }
  }
}

void Communicator::processSending(const std::chrono::milliseconds wait_time_after_sending)
{
  std::chrono::time_point<std::chrono::system_clock> last_sending = std::chrono::system_clock::now();

  while (_is_running) {
    // Wait a minimum time until next message can be sent.
    auto now = std::chrono::system_clock::now();

    while (std::chrono::duration_cast<std::chrono::milliseconds>(now - last_sending) < wait_time_after_sending) {
      const auto diff = wait_time_after_sending - std::chrono::duration_cast<std::chrono::milliseconds>(now - last_sending);
      std::this_thread::sleep_for(diff);
      now = std::chrono::system_clock::now();
    }       

    // Execute Task if Available
    ScheduledSending sending;
    bool sending_data_available = false;
    {
      std::lock_guard guard(_mutex_sending_data);
      if (!_sending_in_progress.empty()) {
        sending = std::move(_sending_in_progress.front());
        _sending_in_progress.pop();
        sending_data_available = true;
      }
    }

    if (!sending_data_available) {
      std::this_thread::sleep_for(1ms);
      continue;
    }

    if (sending.deadline <= std::chrono::steady_clock::now()) {
      continue;
    }

    sending.task();
    last_sending = std::chrono::system_clock::now();
  }
}

void Communicator::processReceiving()
{
  while (_is_running) {
    try {
      message::RxMessageDataBuffer rx_buffer = _device->receive();

      if (rx_buffer.empty()) {
        std::this_thread::sleep_for(1ms);
        continue;
      }

      {
        std::unique_lock lock(_mutex_receiving_data);

        if (_rx_buffer_queue.size() >= _max_rx_buffer_queue_size) {
          // error: max rx buffer queue size is reached. Remove all object except the last one to avoid race conditions.
          while (_rx_buffer_queue.size() > 1) {
            std::stringstream debug_out;
            debug_out << "rx_buffer: " << std::hex;

            for (const auto byte : _rx_buffer_queue.front()) {
              debug_out << static_cast<int>(byte) << " ";
            }

            _rx_buffer_queue.pop();
            RCLCPP_INFO_STREAM(rclcpp::get_logger("Communicator"), debug_out.str());
          }
          throw ComponentError(State::FUNCTIONAL_ERROR, "Max rx buffer queue size is reached.");
        }

        _rx_buffer_queue.emplace(rx_buffer);
        _new_received_data = true;
      }
    }
    catch (std::exception& ex) {
      RCLCPP_ERROR_STREAM(
        rclcpp::get_logger("Communicator"),
        "error occurred during receiving data: what() = " << ex.what()
      );
      continue;
    }
  }
}

} // end namespace ethernet
} // end namespace eduart
} // end namespace robot
