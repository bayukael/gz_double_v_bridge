#include "gz_double_v_bridge/DoubleVBridge.hh"

#include <cstddef>
#include <exception>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Model.hh>

namespace
{
  // The console macros expand to `gz::common::...`, which does not resolve
  // inside the nested `pendarlab::plugin::gz` namespace (where `gz` names that
  // namespace instead of the Gazebo namespace). These wrappers keep logging
  // usable from the class implementation.
  void LogInfo(const std::string &_text)
  {
    gzmsg << _text << std::endl;
  }

  void LogWarning(const std::string &_text)
  {
    gzwarn << _text << std::endl;
  }

  void LogError(const std::string &_text)
  {
    gzerr << _text << std::endl;
  }

  /// \brief Split a whitespace separated list into tokens.
  /// \param[in] _input Raw parameter value.
  /// \return One token per list entry.
  std::vector<std::string> Tokenize(const std::string &_input)
  {
    std::vector<std::string> tokens;
    std::istringstream stream(_input);
    std::string token;
    while (stream >> token)
      tokens.push_back(token);
    return tokens;
  }

  /// \brief Parse a whitespace separated list of doubles.
  ///
  /// A token that is not a complete number is replaced by `_fallback` and a
  /// warning is logged, so one typo does not disable the whole bridge.
  /// \param[in] _input Raw parameter value.
  /// \param[in] _parameter Parameter name, used for logging.
  /// \param[in] _modelName Model name, used for logging.
  /// \param[in] _fallback Value used for malformed tokens.
  /// \return Parsed values, in list order.
  std::vector<double> ParseDoubleList(
      const std::string &_input,
      const std::string &_parameter,
      const std::string &_modelName,
      double _fallback)
  {
    std::vector<double> values;
    const auto tokens = Tokenize(_input);
    for (std::size_t i = 0; i < tokens.size(); ++i)
    {
      try
      {
        std::size_t consumed = 0u;
        const double value = std::stod(tokens[i], &consumed);
        if (consumed != tokens[i].size())
          throw std::invalid_argument(tokens[i]);

        values.push_back(value);
      }
      catch (const std::exception &)
      {
        std::ostringstream warning;
        warning << "DoubleVBridge [" << _modelName << "]: could not parse <"
                << _parameter << "> entry [" << i << "] (\"" << tokens[i]
                << "\"); using " << _fallback << ".";
        LogWarning(warning.str());
        values.push_back(_fallback);
      }
    }
    return values;
  }

  /// \brief Parse a whitespace separated list of integer channel indices.
  ///
  /// A token that is not a complete integer is replaced by `_fallback` and a
  /// warning is logged.
  /// \param[in] _input Raw parameter value.
  /// \param[in] _parameter Parameter name, used for logging.
  /// \param[in] _modelName Model name, used for logging.
  /// \param[in] _fallback Value used for malformed tokens.
  /// \return Parsed values, in list order.
  std::vector<int> ParseIntList(
      const std::string &_input,
      const std::string &_parameter,
      const std::string &_modelName,
      int _fallback)
  {
    std::vector<int> values;
    const auto tokens = Tokenize(_input);
    for (std::size_t i = 0; i < tokens.size(); ++i)
    {
      try
      {
        std::size_t consumed = 0u;
        const long value = std::stol(tokens[i], &consumed);
        if (consumed != tokens[i].size() ||
            value < std::numeric_limits<int>::min() ||
            value > std::numeric_limits<int>::max())
        {
          throw std::invalid_argument(tokens[i]);
        }

        values.push_back(static_cast<int>(value));
      }
      catch (const std::exception &)
      {
        std::ostringstream warning;
        warning << "DoubleVBridge [" << _modelName << "]: could not parse <"
                << _parameter << "> entry [" << i << "] (\"" << tokens[i]
                << "\"); using " << _fallback << ".";
        LogWarning(warning.str());
        values.push_back(_fallback);
      }
    }
    return values;
  }

  /// \brief Read a string parameter, falling back when it is absent or empty.
  /// \param[in] _sdf Plugin SDF element.
  /// \param[in] _name Parameter name.
  /// \param[in] _default Default value.
  /// \return The configured value or the default.
  std::string StringParam(
      const std::shared_ptr<const sdf::Element> &_sdf,
      const std::string &_name,
      const std::string &_default)
  {
    if (_sdf && _sdf->HasElement(_name))
    {
      const std::string value = _sdf->Get<std::string>(_name);
      if (!value.empty())
        return value;
    }
    return _default;
  }

  /// \brief Build `/<model>/<subtopic>` from a model name and a relative
  /// subtopic, tolerating leading slashes in the configured subtopic.
  /// \param[in] _modelName Resolved model name.
  /// \param[in] _subtopic Configured subtopic.
  /// \return Fully qualified topic name.
  std::string ModelTopic(
      const std::string &_modelName, const std::string &_subtopic)
  {
    std::string subtopic = _subtopic;
    while (!subtopic.empty() && subtopic.front() == '/')
      subtopic.erase(subtopic.begin());

    if (subtopic.empty())
      return "/" + _modelName;

    return "/" + _modelName + "/" + subtopic;
  }

  /// \brief Join a list of values for logging.
  /// \param[in] _values Values to join.
  /// \return Space separated representation.
  template <typename T>
  std::string Join(const std::vector<T> &_values)
  {
    std::ostringstream stream;
    for (std::size_t i = 0; i < _values.size(); ++i)
    {
      if (i > 0u)
        stream << " ";
      stream << _values[i];
    }
    if (_values.empty())
      stream << "<empty>";
    return stream.str();
  }

  /// \brief Warn about negative channel indices, which can never be valid.
  /// \param[in] _values Channel map.
  /// \param[in] _parameter Parameter name, used for logging.
  /// \param[in] _modelName Model name, used for logging.
  void WarnNegativeIndices(
      const std::vector<int> &_values,
      const std::string &_parameter,
      const std::string &_modelName)
  {
    for (std::size_t i = 0; i < _values.size(); ++i)
    {
      if (_values[i] < 0)
      {
        std::ostringstream warning;
        warning << "DoubleVBridge [" << _modelName << "]: <" << _parameter
                << "> entry [" << i << "] is a negative channel index ("
                << _values[i] << "); that entry produces no output.";
        LogWarning(warning.str());
      }
    }
  }
}

namespace pendarlab
{
namespace plugin
{
namespace gz
{
  //////////////////////////////////////////////////
  DoubleVBridge::DoubleVBridge() = default;

  //////////////////////////////////////////////////
  void DoubleVBridge::Configure(
      const ::gz::sim::Entity &_entity,
      const std::shared_ptr<const sdf::Element> &_sdf,
      ::gz::sim::EntityComponentManager &_ecm,
      ::gz::sim::EventManager &)
  {
    ::gz::sim::Model model(_entity);
    if (!model.Valid(_ecm))
    {
      LogError("DoubleVBridge must be attached to a model entity; this "
               "instance creates no topics.");
      return;
    }

    const std::string modelName = model.Name(_ecm);
    if (modelName.empty())
    {
      LogError("DoubleVBridge could not resolve the name of its model "
               "entity; this instance creates no topics.");
      return;
    }

    const std::string inputSubtopic = StringParam(
        _sdf, "input_subtopic", "actuator_commands/original_val");
    const std::string outputSubtopic = StringParam(
        _sdf, "output_subtopic", "actuator_commands/scaled_val");

    this->inputTopic = ModelTopic(modelName, inputSubtopic);
    this->outputTopic = ModelTopic(modelName, outputSubtopic);

    this->scale = ParseDoubleList(
        StringParam(_sdf, "scale", ""), "scale", modelName, 1.0);
    this->offset = ParseDoubleList(
        StringParam(_sdf, "offset", ""), "offset", modelName, 0.0);
    this->velCmdMap = ParseIntList(
        StringParam(_sdf, "vel_cmd_map", ""), "vel_cmd_map", modelName, 0);
    this->posCmdMap = ParseIntList(
        StringParam(_sdf, "pos_cmd_map", ""), "pos_cmd_map", modelName, 0);

    WarnNegativeIndices(this->velCmdMap, "vel_cmd_map", modelName);
    WarnNegativeIndices(this->posCmdMap, "pos_cmd_map", modelName);

    this->actuatorPub =
        this->node.Advertise<::gz::msgs::Actuators>(this->outputTopic);
    if (!this->actuatorPub.Valid())
    {
      LogError("DoubleVBridge [" + modelName + "]: could not advertise [" +
               this->outputTopic + "].");
      return;
    }

    for (std::size_t i = 0; i < this->posCmdMap.size(); ++i)
    {
      const std::string topic =
          "/model/" + modelName + "/servo_" + std::to_string(i);
      auto publisher = this->node.Advertise<::gz::msgs::Double>(topic);
      if (!publisher.Valid())
      {
        LogError("DoubleVBridge [" + modelName + "]: could not advertise [" +
                 topic + "].");
        return;
      }
      this->servoPubs.push_back(publisher);
    }

    if (!this->node.Subscribe(
          this->inputTopic, &DoubleVBridge::OnDoubleV, this))
    {
      LogError("DoubleVBridge [" + modelName + "]: could not subscribe to [" +
               this->inputTopic + "].");
      return;
    }

    std::ostringstream info;
    info << "DoubleVBridge configured for model [" << modelName << "]\n"
         << "  input : " << this->inputTopic << " (gz.msgs.Double_V)\n"
         << "  output: " << this->outputTopic << " (gz.msgs.Actuators)\n"
         << "  scale : " << Join(this->scale) << "\n"
         << "  offset: " << Join(this->offset) << "\n"
         << "  vel_cmd_map: " << Join(this->velCmdMap)
         << " (Actuators.velocity slot <- input channel)\n"
         << "  pos_cmd_map: " << Join(this->posCmdMap)
         << " (/model/" << modelName
         << "/servo_<list position> <- input channel)";
    LogInfo(info.str());

    if (this->velCmdMap.empty())
    {
      LogWarning("DoubleVBridge [" + modelName +
                 "]: <vel_cmd_map> is empty; every incoming command will "
                 "produce an Actuators message with no velocity entries.");
    }
  }

  //////////////////////////////////////////////////
  void DoubleVBridge::OnDoubleV(const ::gz::msgs::Double_V &_msg)
  {
    const std::size_t channelCount =
        static_cast<std::size_t>(_msg.data_size());

    std::vector<double> scaled(channelCount, 0.0);
    for (std::size_t i = 0; i < channelCount; ++i)
    {
      const double channelScale = i < this->scale.size() ? this->scale[i] : 1.0;
      const double channelOffset =
          i < this->offset.size() ? this->offset[i] : 0.0;
      scaled[i] =
          _msg.data(static_cast<int>(i)) * channelScale + channelOffset;
    }

    // Position channels react first, mirroring the reference implementation.
    for (std::size_t i = 0; i < this->posCmdMap.size(); ++i)
    {
      const int channel = this->posCmdMap[i];
      if (channel < 0)
        continue;

      if (static_cast<std::size_t>(channel) >= channelCount)
      {
        if (!this->positionRangeWarned.exchange(true))
        {
          std::ostringstream warning;
          warning << "DoubleVBridge: <pos_cmd_map> entry [" << i
                  << "] refers to input channel " << channel
                  << " but the incoming Double_V only has " << channelCount
                  << " values; no message is published on servo_" << i
                  << " for this command.";
          LogWarning(warning.str());
        }
        continue;
      }

      ::gz::msgs::Double servoMsg;
      servoMsg.set_data(scaled[static_cast<std::size_t>(channel)]);
      this->servoPubs[i].Publish(servoMsg);
    }

    ::gz::msgs::Actuators actuatorsMsg;
    actuatorsMsg.mutable_velocity()->Resize(
        static_cast<int>(this->velCmdMap.size()), 0.0);

    for (std::size_t i = 0; i < this->velCmdMap.size(); ++i)
    {
      const int channel = this->velCmdMap[i];
      if (channel < 0)
        continue;

      if (static_cast<std::size_t>(channel) >= channelCount)
      {
        if (!this->velocityRangeWarned.exchange(true))
        {
          std::ostringstream warning;
          warning << "DoubleVBridge: <vel_cmd_map> entry [" << i
                  << "] refers to input channel " << channel
                  << " but the incoming Double_V only has " << channelCount
                  << " values; Actuators.velocity[" << i
                  << "] stays 0.0 for this command.";
          LogWarning(warning.str());
        }
        continue;
      }

      actuatorsMsg.set_velocity(
          static_cast<int>(i), scaled[static_cast<std::size_t>(channel)]);
    }

    this->actuatorPub.Publish(actuatorsMsg);
  }
}
}
}

GZ_ADD_PLUGIN(
    pendarlab::plugin::gz::DoubleVBridge,
    gz::sim::System,
    pendarlab::plugin::gz::DoubleVBridge::ISystemConfigure)
