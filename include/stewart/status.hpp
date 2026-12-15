// A small result type: either ok, or an error with a reason an operator can read.
#pragma once

#include <string>
#include <utility>

namespace stewart {

class Status {
 public:
  static Status ok() { return Status(true, {}); }
  static Status error(std::string message) { return Status(false, std::move(message)); }

  bool isOk() const { return ok_; }
  explicit operator bool() const { return ok_; }
  const std::string& message() const { return message_; }

 private:
  Status(bool ok, std::string message) : ok_(ok), message_(std::move(message)) {}
  bool ok_;
  std::string message_;
};

}  // namespace stewart
