#include "social_actor_control_gz/actor_command.hpp"

#include <gtest/gtest.h>

using social_actor_control_gz::ActorCommandType;
using social_actor_control_gz::ParseCommand;
using social_actor_control_gz::ToString;

TEST(ActorCommand, ParsesTextCommands)
{
  ActorCommandType command;
  ASSERT_TRUE(ParseCommand("start", command));
  EXPECT_EQ(ActorCommandType::Start, command);

  ASSERT_TRUE(ParseCommand("STOP", command));
  EXPECT_EQ(ActorCommandType::Stop, command);

  ASSERT_TRUE(ParseCommand("Reset", command));
  EXPECT_EQ(ActorCommandType::Reset, command);
}

TEST(ActorCommand, ParsesNumericCommands)
{
  ActorCommandType command;
  ASSERT_TRUE(ParseCommand("1", command));
  EXPECT_EQ(ActorCommandType::Start, command);

  ASSERT_TRUE(ParseCommand("2", command));
  EXPECT_EQ(ActorCommandType::Stop, command);

  ASSERT_TRUE(ParseCommand("3", command));
  EXPECT_EQ(ActorCommandType::Reset, command);
}

TEST(ActorCommand, RejectsUnknownCommand)
{
  ActorCommandType command = ActorCommandType::Start;
  EXPECT_FALSE(ParseCommand("dance", command));
  EXPECT_EQ(ActorCommandType::Start, command);
}

TEST(ActorCommand, ConvertsToString)
{
  EXPECT_STREQ("start", ToString(ActorCommandType::Start));
  EXPECT_STREQ("stop", ToString(ActorCommandType::Stop));
  EXPECT_STREQ("reset", ToString(ActorCommandType::Reset));
}
