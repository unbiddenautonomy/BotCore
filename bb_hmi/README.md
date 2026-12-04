# bb_hmi

HMI hub, phone page, mode light and the glove screen plugin.

Empty for now. `bb_testing/stub_servers` answers UNSUPPORTED on `/hmi/ask_user`.

The rest of the stack speaks two interfaces to a person: `/hmi/say` (`std_msgs/String`) to tell and the `AskUser` action to ask. The hub serves both and routes each to the device of the active mode, with the phone page as the fallback. No answer inside the timeout returns choice -1.
