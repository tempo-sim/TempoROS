// Copyright Tempo Simulation, LLC. All Rights Reserved

#include "TempoROS.h"

#include "TempoROSAllocator.h"
#include "TempoROSEnvironment.h"
#include "TempoROSSettings.h"

#if WITH_EDITOR
#include "IHotReload.h"
#endif

#include <algorithm>

#if PLATFORM_WINDOWS
#include "Windows/AllowWindowsPlatformTypes.h"
#include <shellapi.h>
#include "Windows/HideWindowsPlatformTypes.h"
#elif PLATFORM_MAC
#include <crt_externs.h>
#elif PLATFORM_LINUX
#include <fstream>
#include <iterator>
#endif

#define LOCTEXT_NAMESPACE "FTempoROSModule"

#include "rcl/arguments.h"
#include "rcl/error_handling.h"
#include "rclcpp/utilities.hpp"

DEFINE_LOG_CATEGORY(LogTempoROS);

namespace
{
	// The process's arguments, after the program name, exactly as it was given them. Unreal's FCommandLine
	// can't be split back into these: Mac turns a:=[1, 2] into a:="[1, 2]" and every $ into ", Linux wraps
	// arguments with spaces in quotes without escaping the quotes inside, and Windows leaves \" escapes in.
	std::vector<std::string> GetProcessArgs()
	{
		std::vector<std::string> Args;
#if PLATFORM_WINDOWS
		int Argc = 0;
		if (LPWSTR* Argv = CommandLineToArgvW(GetCommandLineW(), &Argc))
		{
			for (int Index = 1; Index < Argc; ++Index)
			{
				Args.push_back(TCHAR_TO_UTF8(Argv[Index]));
			}
			LocalFree(Argv);
		}
#elif PLATFORM_MAC
		const int Argc = *_NSGetArgc();
		char** Argv = *_NSGetArgv();
		for (int Index = 1; Index < Argc; ++Index)
		{
			Args.push_back(Argv[Index]);
		}
#elif PLATFORM_LINUX
		// NUL-separated, with a trailing NUL.
		std::ifstream CmdlineFile("/proc/self/cmdline", std::ios::binary);
		const std::string Cmdline((std::istreambuf_iterator<char>(CmdlineFile)), std::istreambuf_iterator<char>());
		for (size_t Start = Cmdline.find('\0'); Start != std::string::npos && Start + 1 < Cmdline.size();)
		{
			const size_t End = Cmdline.find('\0', Start + 1);
			Args.push_back(Cmdline.substr(Start + 1, End == std::string::npos ? std::string::npos : End - Start - 1));
			Start = End;
		}
#endif
		return Args;
	}

	// The process's ROS arguments: everything from the first --ros-args on, minus anything in a --ros-args
	// section that ROS doesn't recognize. A section runs until --, so without one, Unreal arguments after the
	// ROS ones (--ros-args -r /a:=/b -log) land in it, and rclcpp::init would throw on them, leaving TempoROS
	// unavailable. Those are dropped with a warning instead.
	std::vector<std::string> GetROSArgs()
	{
		std::vector<std::string> ProcessArgs = GetProcessArgs();
		const auto ROSArgsIt = std::find(ProcessArgs.begin(), ProcessArgs.end(), "--ros-args");
		if (ROSArgsIt == ProcessArgs.end())
		{
			return {};
		}
		std::vector<std::string> Args = { "TempoROS" };
		Args.insert(Args.end(), ROSArgsIt, ProcessArgs.end());

		std::vector<const char*> Argv;
		for (const std::string& Arg : Args)
		{
			Argv.push_back(Arg.c_str());
		}
		const rcl_allocator_t Allocator = rcl_get_default_allocator();
		rcl_arguments_t Parsed = rcl_get_zero_initialized_arguments();
		// If parsing fails (a malformed ROS argument, e.g. -r with no remap rule), keep every argument, so
		// rclcpp::init reports the problem.
		if (rcl_parse_arguments(static_cast<int>(Argv.size()), Argv.data(), Allocator, &Parsed) == RCL_RET_OK)
		{
			int* UnknownIndices = nullptr;
			const int NumUnknown = rcl_arguments_get_count_unparsed_ros(&Parsed);
			if (NumUnknown > 0 && rcl_arguments_get_unparsed_ros(&Parsed, Allocator, &UnknownIndices) == RCL_RET_OK)
			{
				std::vector<bool> bIsUnknown(Args.size(), false);
				FString Dropped;
				for (int Index = 0; Index < NumUnknown; ++Index)
				{
					bIsUnknown[UnknownIndices[Index]] = true;
					Dropped += FString::Printf(TEXT(" %s"), UTF8_TO_TCHAR(Args[UnknownIndices[Index]].c_str()));
				}
				Allocator.deallocate(UnknownIndices, Allocator.state);
				UE_LOG(LogTempoROS, Warning, TEXT("Ignoring arguments that are not ROS arguments in the --ros-args section of the command line:%s. End the section with -- to pass arguments after it to Unreal only."), *Dropped);
				std::vector<std::string> KnownArgs;
				for (size_t Index = 0; Index < Args.size(); ++Index)
				{
					if (!bIsUnknown[Index])
					{
						KnownArgs.push_back(MoveTemp(Args[Index]));
					}
				}
				Args = MoveTemp(KnownArgs);
			}
			// Only a successful parse leaves anything to free: a failed one finalizes Parsed itself.
			if (rcl_arguments_fini(&Parsed) != RCL_RET_OK)
			{
				UE_LOG(LogTempoROS, Warning, TEXT("Failed to free parsed ROS arguments: %s"), UTF8_TO_TCHAR(rcl_get_error_string().str));
			}
		}
		// Clear any error the parse set, so it isn't reported later as part of an unrelated failure.
		rcl_reset_error();
		return Args;
	}
}

void FTempoROSModule::StartupModule()
{
	// Route rclcpp's default std::pmr allocations through Unreal's allocator before anything in rclcpp runs.
	SetUnrealDefaultMemoryResource();

	// AMENT_PREFIX_PATH is set by TempoROSBootstrap (LoadingPhase EarliestPossible). It cannot be
	// set here: the ROS libraries this module links are already mapped by the time StartupModule
	// runs, and libimage_transport's static initializers read it. See SetAmentPrefixPath.
	InitROS();

#if WITH_EDITOR
	IHotReloadModule::Get().OnModuleCompilerStarted().AddLambda([this](bool bIsAsyncCompile)
	{
		ShutdownROS();
	});

	IHotReloadModule::Get().OnModuleCompilerFinished().AddLambda([this](const FString&, ECompilationResult::Type, bool)
	{
		InitROS();
	});
#endif

	GetMutableDefault<UTempoROSSettings>()->TempoROSSettingsChangedEvent.AddRaw(this, &FTempoROSModule::InitROS);
}

void FTempoROSModule::ShutdownModule()
{
	ShutdownROS();
}

bool FTempoROSModule::IsROSInitialized()
{
	// rclcpp::ok() reports whether the global default context is valid: false before rclcpp::init succeeds
	// and after rclcpp::shutdown. (rclcpp's signal handlers are not installed; see InitROS.)
	return rclcpp::ok();
}

void FTempoROSModule::InitROS()
{
	if (bROSInitialized)
	{
		ShutdownROS();
	}

	// RMW_IMPLEMENTATION
	const UTempoROSSettings* TempoROSSettings = GetDefault<UTempoROSSettings>();
	switch (const ERMWImplementation RMWImplementation = TempoROSSettings->GetRMWImplementation())
	{
	case ERMWImplementation::CycloneDDS:
		{
			SetEnvironmentVar(TEXT("RMW_IMPLEMENTATION"), TEXT("rmw_cyclonedds_cpp"));
			break;
		}
	case ERMWImplementation::FastRTPS:
		{
			SetEnvironmentVar(TEXT("RMW_IMPLEMENTATION"), TEXT("rmw_fastrtps_cpp"));
			break;
		}
	}

#if PLATFORM_LINUX
	// CYCLONEDDS_URI
	const FString CycloneDDS_URI = TempoROSSettings->GetCycloneDDS_URI();
	if (!CycloneDDS_URI.IsEmpty())
	{
		if (FPaths::FileExists(CycloneDDS_URI))
		{
			SetEnvironmentVar(TEXT("CYCLONEDDS_URI"), *FString::Printf(TEXT("file://%s"), *TempoROSSettings->GetCycloneDDS_URI()));
		}
		else
		{
			UE_LOG(LogTempoROS, Error, TEXT("Configured CycloneDDS URI file not found: %s"), *CycloneDDS_URI);
		}
	}
#endif

#if PLATFORM_MAC
	// By default CycloneDDS wakes a receive thread at shutdown by sending a UDP packet to itself, then joins
	// it. Where that packet doesn't arrive (something on the machine blocks it), the join never returns and
	// Unreal hangs at exit, destroying the last node. With a single receive thread CycloneDDS signals it
	// through a local pipe instead. CYCLONEDDS_URI is a comma-separated list in which later entries win, so
	// this goes first, and whatever the user has set there still applies.
	const FString SingleReceiveThread = TEXT("<CycloneDDS><Domain id=\"any\"><Internal><MultipleReceiveThreads>false</MultipleReceiveThreads></Internal></Domain></CycloneDDS>");
	const FString UserCycloneDDS_URI = FPlatformMisc::GetEnvironmentVariable(TEXT("CYCLONEDDS_URI"));
	// ROS can be initialized more than once in a process.
	if (!UserCycloneDDS_URI.StartsWith(SingleReceiveThread))
	{
		SetEnvironmentVar(TEXT("CYCLONEDDS_URI"), UserCycloneDDS_URI.IsEmpty() ? *SingleReceiveThread : *(SingleReceiveThread + TEXT(",") + UserCycloneDDS_URI));
	}
#endif

	// ROS_DOMAIN_ID
	SetEnvironmentVar(TEXT("ROS_DOMAIN_ID"), *FString::FromInt(TempoROSSettings->GetROSDomainID()));

	try
	{
		// Leave SIGINT/SIGTERM to Unreal. With rclcpp's default (SignalHandlerOptions::All) its own handler
		// replaces the engine's and shuts the global context down the moment the signal arrives, while the
		// engine is still running frames: the next node or publisher created against that dead context
		// throws ("rcl node's context is invalid"), e.g. a TF broadcaster created during a map load. Unreal's
		// handler requests a graceful exit instead, and ShutdownModule shuts rclcpp down at the right time.
		//
		// The process's --ros-args go to rclcpp, so the usual ROS arguments work, e.g. remaps from a launch
		// file: UnrealEditor ... --ros-args -r /from:=/to
		const std::vector<std::string> Args = GetROSArgs();
		std::vector<const char*> Argv;
		FString ArgsString;
		for (const std::string& Arg : Args)
		{
			Argv.push_back(Arg.c_str());
			if (Argv.size() > 1)
			{
				ArgsString += FString::Printf(TEXT(" %s"), UTF8_TO_TCHAR(Arg.c_str()));
			}
		}
		rclcpp::init(static_cast<int>(Argv.size()), Argv.data(), rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
		if (!ArgsString.IsEmpty())
		{
			UE_LOG(LogTempoROS, Display, TEXT("Initialized rclcpp with arguments from the command line:%s"), *ArgsString);
		}
	}
	catch (const std::exception& E)
	{
		// Leave bROSInitialized false. Otherwise the failure is silent here and only resurfaces later,
		// as a confusing error from every UTempoROSNode::Create call against an uninitialized context.
		UE_LOG(LogTempoROS, Error, TEXT("Failed to initialize rclcpp with error: %s. TempoROS will be unavailable."), UTF8_TO_TCHAR(E.what()));
		return;
	}

	bROSInitialized = true;
}

void FTempoROSModule::ShutdownROS()
{
	if (bROSInitialized)
	{
		try
		{
			rclcpp::shutdown();
		}
		catch (const std::exception& E)
		{
			UE_LOG(LogTempoROS, Error, TEXT("Failed to shut down rclcpp with error: %s"), UTF8_TO_TCHAR(E.what()));
		}

		bROSInitialized = false;
	}
	else
	{
		UE_LOG(LogTempoROS, Warning, TEXT("ShutdownROS called when ROS was not initialized"));
	}
}

#undef LOCTEXT_NAMESPACE

IMPLEMENT_MODULE(FTempoROSModule, TempoROS)
