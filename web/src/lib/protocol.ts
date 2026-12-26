import {
  create,
  fromBinary,
  getOption,
  hasOption,
  toBinary,
  type DescFile,
  type DescMessage,
  type MessageInitShape,
  type MessageShape,
} from "@bufbuild/protobuf";
import { base64Encode } from "@bufbuild/protobuf/wire";
import { FileDescriptorSetSchema } from "@bufbuild/protobuf/wkt";
import { file_auto_battlebot_msg_command_command } from "../generated/msg/auto_battlebot/msg/command/command_pb";
import { command_topic, status_topic } from "../generated/msg/auto_battlebot/msg/topic_pb";

export type CommandFields<T extends DescMessage> = Omit<MessageShape<T>, "$typeName" | "$unknown">;

export const COMMAND_SCHEMAS: DescMessage[] =
  file_auto_battlebot_msg_command_command.messages.filter((m) => hasOption(m, command_topic));

export function statusTopic(schema: DescMessage): string {
  if (!hasOption(schema, status_topic)) throw new Error(`${schema.typeName} has no status topic`);
  return getOption(schema, status_topic).name;
}

export function commandTopic(schema: DescMessage): string {
  if (!hasOption(schema, command_topic)) throw new Error(`${schema.typeName} has no command topic`);
  return getOption(schema, command_topic).name;
}

export function decodeStatus<T extends DescMessage>(
  schema: T,
  encoding: string,
  data: Uint8Array,
): MessageShape<T> | null {
  if (encoding !== "protobuf") return null;
  try {
    return fromBinary(schema, data);
  } catch {
    return null;
  }
}

export function encodeCommand<T extends DescMessage>(
  schema: T,
  fields: CommandFields<T>,
): Uint8Array<ArrayBuffer> {
  return toBinary(schema, create(schema, fields as unknown as MessageInitShape<T>));
}

export function fileDescriptorSet(file: DescFile): string {
  const files = new Map<string, DescFile>();
  const add = (f: DescFile) => {
    if (files.has(f.name)) return;
    f.dependencies.forEach(add);
    files.set(f.name, f);
  };
  add(file);
  const set = create(FileDescriptorSetSchema, { file: [...files.values()].map((f) => f.proto) });
  return base64Encode(toBinary(FileDescriptorSetSchema, set));
}
